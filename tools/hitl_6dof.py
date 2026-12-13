#!/usr/bin/env python3
"""Closed-loop 6-DOF Hardware-In-The-Loop (HITL) flight on the MARS board.

Drives the STM32 flight computer over USB (`mode stream [servos]`) with live
6-DOF J615 sensor data from `voyager-controller-rocketpy`, feeds the STM32's
`cmd0..3` canard commands back into the 6-DOF actuator & aerodynamics model,
and logs both 6-DOF truth and STM32 replies.
"""
import argparse
import csv
import math
import sys
import time
from dataclasses import replace
from pathlib import Path

TOOLS_DIR = Path(__file__).resolve().parent
CANARDS_DIR = TOOLS_DIR.parent
HPRC_DIR = CANARDS_DIR.parent
VOYAGER_SRC = HPRC_DIR / "voyager-controller-rocketpy" / "src"

# Allow importing pyserial from PlatformIO's penv when running inside voyager's venv.
PIO_SITE = Path.home() / ".platformio" / "penv" / "Lib" / "site-packages"
if PIO_SITE.exists() and str(PIO_SITE) not in sys.path:
    sys.path.append(str(PIO_SITE))
if str(VOYAGER_SRC) not in sys.path:
    sys.path.insert(0, str(VOYAGER_SRC))
if str(TOOLS_DIR) not in sys.path:
    sys.path.insert(0, str(TOOLS_DIR))

import numpy as np
from scipy.spatial.transform import Rotation

from rollsim.aero_synthesis import AeroSynthesisModel
from rollsim.atmosphere import Atmosphere
from rollsim.attitude_config import load_attitude_control
from rollsim.attitude_controller import CanardActuators
from rollsim.attitude_model import attitude_error
from rollsim.flight_6dof import _DeflectionHistory, _cross3, _euler313_to_quat_xyzw, _quat_to_rotmat
from rollsim.propulsion import PropulsionModel
from rollsim.vehicle import load_vehicle

import usb_stream

INPUT_HEADER = usb_stream.INPUT_HEADER
ARM_CMDS = "0:-1:0|2:-1:0"  # EnterPreFlight | CanardsEnable
MAG_ENU_UT = np.array([0.0, 20.0, -45.0], dtype=float)  # North + Down in ENU


def sim_body_to_imu_sensor(v_sim: np.ndarray) -> np.ndarray:
    """Map voyager body [x=pitch, y=yaw, z=roll(+nose)] -> MARS IMU sensor axes."""
    return np.array([-float(v_sim[0]), -float(v_sim[1]), float(v_sim[2])], dtype=float)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="STM32 serial port (default: auto-detect 0483:5740)")
    parser.add_argument("--no-reset", action="store_true", help="Open port immediately without waiting for reset")
    parser.add_argument("--servos", action="store_true", help="Move real servos on the board")
    parser.add_argument("--rate", type=float, default=208.0, help="Sample rate Hz (default 208)")
    parser.add_argument("--pace", type=float, default=4.0, help="Real-time multiplier (e.g. 4.0 for 4x; 0 = unpaced)")
    parser.add_argument("--p-dps", type=float, default=53.0, help="Off-rail roll rate p [deg/s]")
    parser.add_argument("--q-dps", type=float, default=20.0, help="Off-rail pitch rate q [deg/s]")
    parser.add_argument("--r-dps", type=float, default=20.0, help="Off-rail yaw rate r [deg/s]")
    parser.add_argument("--pad-s", type=float, default=15.5, help="Pad duration before launch (must exceed 13.8s Morse + ~0.7s align)")
    parser.add_argument("--duration", type=float, default=12.0, help="Max flight duration after launch [s]")
    parser.add_argument("--crosswind", type=float, default=None, help="Override crosswind wind_u [m/s]")
    parser.add_argument("--roll-gust-accel", type=float, default=0.0, help="External roll accel gust [rad/s^2]")
    parser.add_argument("--roll-gust-start", type=float, default=0.70, help="Flight time when roll gust starts [s]")
    parser.add_argument("--roll-gust-dur", type=float, default=0.15, help="Roll gust duration [s]")
    parser.add_argument("--output", type=Path, default=CANARDS_DIR / "logs" / "hitl_6dof.csv")
    args = parser.parse_args()

    cfg = replace(load_attitude_control(HPRC_DIR / "voyager-controller-rocketpy/configs/control_smc.yaml"), rate=args.rate)
    veh_path = HPRC_DIR / "voyager-controller-rocketpy/configs/vehicle_redesigned_j615.yaml"
    veh = load_vehicle(veh_path)
    if args.crosswind is not None:
        veh = {**veh, "environment": {**veh["environment"], "wind_u": float(args.crosswind), "wind_v": 0.0}}
    atm = Atmosphere.from_vehicle(veh)
    prop = PropulsionModel(veh, base_path=veh_path.parent)
    aero = AeroSynthesisModel(veh, base_path=veh_path.parent)

    dt = 1.0 / args.rate
    period_us = int(round(1e6 / args.rate))

    # Initial attitude: vertical (nose = ENU +z), rail button angular_position.
    flight_cfg = veh["flight"]
    rail_len = float(flight_cfg["rail_length"])
    upper_btn = float(veh.get("rail_buttons", {}).get("upper_button_position", 0.0))
    effective_rail = max(0.0, rail_len - abs(prop.nozzle_pos - upper_btn))

    psi_init = -math.radians(float(flight_cfg.get("heading", 0.0)))
    theta_init = math.radians(float(flight_cfg.get("inclination", 90.0)) - 90.0)
    phi_init = math.radians(float(veh.get("rail_buttons", {}).get("angular_position", 0.0)))
    q0 = _euler313_to_quat_xyzw(phi_init, theta_init, psi_init)
    reference = Rotation.from_quat(q0)
    r_launch = np.array([0.0, 0.0, atm.elevation], dtype=float)
    state = np.r_[r_launch, np.zeros(3), q0, np.zeros(3)]

    off_rail_rate = np.deg2rad([args.q_dps, args.r_dps, args.p_dps])
    pending_rail_rate = True
    on_rail = effective_rail > 0.0

    lat_rad = math.radians(atm.latitude)
    w_earth = np.array([0.0, 7.292115e-5 * math.cos(lat_rad), 7.292115e-5 * math.sin(lat_rad)], dtype=float)

    actuators = CanardActuators(cfg.actuator)
    delay_buf = _DeflectionHistory()

    def eval_rhs_and_sf(t, y, delta_held, rail_active):
        pos, vel, quat, omega = y[:3], y[3:6], y[6:10], y[10:13]
        qn = quat / math.sqrt(float(np.dot(quat, quat)))
        k_mat = _quat_to_rotmat(qn)
        kt_mat = k_mat.T
        alt = float(pos[2])
        at = atm.state(alt)
        ms = prop.state(t)
        v_air_inertial = np.array([vel[0] - at.wind_u, vel[1] - at.wind_v, vel[2]], dtype=float)
        speed_cg = math.sqrt(float(np.dot(v_air_inertial, v_air_inertial)))
        mach = speed_cg / at.speed_of_sound
        powered = prop.burn_start < t < prop.burn_end

        if rail_active:
            cd0 = aero._base_drag_cd(mach, powered)
            r3 = -0.5 * at.density * (speed_cg ** 2) * aero.ref_area * cd0
            axial_world = k_mat[:, 2]
            g_proj = at.gravity * axial_world[2]
            a_rail = (r3 + ms.thrust) / ms.total_mass - g_proj
            if a_rail > 0.0 or float(np.dot(vel, vel)) > 0.0:
                acc = a_rail * axial_world
                sf_body = kt_mat @ np.array([0.0, 0.0, at.gravity]) + np.array([0.0, 0.0, a_rail])
            else:
                acc = np.zeros(3)
                sf_body = kt_mat @ np.array([0.0, 0.0, at.gravity])
            return np.r_[vel, acc, np.zeros(4), np.zeros(3)], sf_body, None

        r_cm_vec = np.array([0.0, 0.0, ms.r_cm])
        r_cm_dot_vec = np.array([0.0, 0.0, ms.r_cm_dot])
        r_cm_ddot_vec = np.array([0.0, 0.0, ms.r_cm_ddot])
        r_noz_vec = np.array([0.0, 0.0, ms.nozzle_to_cdm])

        vb_cm = kt_mat @ v_air_inertial + _cross3(omega, r_cm_vec)
        tau_lag = aero.transport_delay(math.sqrt(float(np.dot(vb_cm, vb_cm))))
        delayed_d = delay_buf.at(t - tau_lag) if tau_lag > 0 else delta_held

        f_aero, m_aero_cg, diag = aero.forces_and_moments(
            vb_cm, omega, mach, at.density, at.dynamic_viscosity, ms.cg,
            delta_held, delayed_delta=delayed_d, powered=powered, scenario_factor=1.0,
        )
        m_aero_cdm = m_aero_cg + _cross3(r_cm_vec, f_aero)

        weight_body = kt_mat @ np.array([0.0, 0.0, -ms.total_mass * at.gravity])
        t00 = ms.total_mass * r_cm_vec
        t03 = 2.0 * ms.mass_flow_rate * (r_noz_vec - r_cm_vec) - 2.0 * ms.total_mass * r_cm_dot_vec
        f_thrust = np.array([0.0, 0.0, ms.thrust], dtype=float)
        t04 = (
            f_thrust
            - ms.total_mass * r_cm_ddot_vec
            - 2.0 * ms.mass_flow_rate * r_cm_dot_vec
            + ms.mass_flow_accel * (r_noz_vec - r_cm_vec)
        )
        t05 = ms.mass_flow_rate * ms.nozzle_gyration - ms.inertia_cdm_dot

        t20 = _cross3(_cross3(omega, t00), omega) + _cross3(omega, t03) + t04 + weight_body + f_aero
        gust_active = (args.roll_gust_accel != 0.0 and
                       args.roll_gust_start <= t <= args.roll_gust_start + args.roll_gust_dur)
        gust_moment = np.array([0.0, 0.0, ms.inertia_cm[2] * args.roll_gust_accel]) if gust_active else np.zeros(3)
        t21 = (_cross3(ms.inertia_cdm * omega, omega) + t05 * omega
               - _cross3(weight_body, r_cm_vec) + m_aero_cdm + gust_moment)
        w_dot = (t21 + _cross3(t20, r_cm_vec)) / ms.inertia_cm
        v_dot = k_mat @ (t20 / ms.total_mass + _cross3(r_cm_vec, w_dot)) - 2.0 * _cross3(w_earth, vel)

        qx, qy, qz, qw = qn
        out = np.empty(13, dtype=float)
        out[0:3] = vel
        out[3:6] = v_dot
        out[6] = 0.5 * (qw * omega[0] + qy * omega[2] - qz * omega[1])
        out[7] = 0.5 * (qw * omega[1] - qx * omega[2] + qz * omega[0])
        out[8] = 0.5 * (qw * omega[2] + qx * omega[1] - qy * omega[0])
        out[9] = 0.5 * (-qx * omega[0] - qy * omega[1] - qz * omega[2])
        out[10:13] = w_dot

        sf_body = (f_thrust + f_aero) / ms.total_mass
        return out, sf_body, diag

    # Connect to the STM32 board over USB stream.
    mode_line = "mode stream" + (" servos" if args.servos else "")
    ser = usb_stream.connect(args.port, mode_line, args.no_reset)
    buf = bytearray()
    end = time.monotonic() + usb_stream.READY_TIMEOUT_S
    while True:
        line = usb_stream.read_line(ser, max(0.0, end - time.monotonic()), buf)
        if line is None:
            raise SystemExit("Timed out waiting for '# stream ready'")
        print(f"board: {line}", file=sys.stderr, flush=True)
        if line.strip() == usb_stream.READY_LINE:
            break

    # Send CSV header and read board's reply header.
    ser.write((INPUT_HEADER + "\n").encode())
    reply_header = usb_stream.read_line(ser, 2.0, buf)
    if reply_header is None or reply_header.startswith("!ERR"):
        raise SystemExit(f"Bad header reply: {reply_header}")
    board_cols = reply_header.split(",")
    col_idx = {name: i for i, name in enumerate(board_cols)}

    args.output.parent.mkdir(parents=True, exist_ok=True)
    extra_cols = ["phase", "t_flight", "true_alt_m", "true_speed_mps", "roll_err_deg", "pitch_err_deg",
                  "yaw_err_deg", "true_p_dps", "true_q_dps", "true_r_dps", "true_sign", "true_r_rev",
                  "act0_deg", "act1_deg", "act2_deg", "act3_deg"]

    pad_steps = int(round(args.pad_s * args.rate))
    arm_step = int(round(0.5 * args.rate))
    t0_us = 1_000_000
    t_wall0 = time.monotonic()

    summary_states = []
    ctrl_rows = []
    max_alt = 0.0
    apogee_reached = False
    flight_k = 0
    total_steps = 0
    errors = 0

    with open(args.output, "w", newline="") as f_out:
        writer = csv.writer(f_out)
        writer.writerow(board_cols + extra_cols)

        step_idx = 0
        while True:
            t_sim = step_idx * dt
            t_us = t0_us + step_idx * period_us

            if args.pace > 0.0:
                wait_s = t_wall0 + (t_sim / args.pace) - time.monotonic()
                if wait_s > 0.0:
                    time.sleep(wait_s)

            if step_idx < pad_steps:
                phase = "pad"
                t_flight = 0.0
                actual = np.zeros(4)
                rot = Rotation.from_quat(state[6:10])
                at = atm.state(float(state[2]))
                sf_sim = rot.inv().apply(np.array([0.0, 0.0, at.gravity]))
                omega_sim = np.zeros(3)
                mag_sim = rot.inv().apply(MAG_ENU_UT)
                cmds = ARM_CMDS if step_idx == arm_step else ""
                true_sign = 1
                true_r_rev = 0.0
            else:
                phase = "flight"
                t_flight = flight_k * dt
                actual = actuators.advance(t_flight)
                delay_buf.push(t_flight, actual)

                rot = Rotation.from_quat(state[6:10])
                at = atm.state(float(state[2]))
                omega_sim = state[10:13]
                mag_sim = rot.inv().apply(MAG_ENU_UT)
                prev_skip = getattr(aero, "_skip_diag", False)
                aero._skip_diag = False
                _, sf_sim, diag = eval_rhs_and_sf(t_flight, state, actual, on_rail)
                aero._skip_diag = prev_skip
                cmds = ""
                if diag is not None:
                    ratio = float(diag.get("ratio", 1.0))
                    factor = float(diag.get("factor", 1.0))
                    true_sign = int(np.sign(factor * ratio)) if (factor * ratio) != 0 else 1
                    true_r_rev = float(diag.get("r_rev", 0.0))
                else:
                    true_sign = 1
                    true_r_rev = 0.0

            sf_imu = sim_body_to_imu_sensor(sf_sim)
            gyro_imu = sim_body_to_imu_sensor(omega_sim)
            mag_imu = sim_body_to_imu_sensor(mag_sim)
            mag_new = 1 if step_idx % 2 == 0 else 0
            baro_new = 1 if step_idx % 2 == 0 else 0
            p_pa = at.pressure
            temp_c = at.temperature - 273.15

            row_str = ",".join([
                str(t_us), "1",
                f"{sf_imu[0]:.9g}", f"{sf_imu[1]:.9g}", f"{sf_imu[2]:.9g}",
                f"{gyro_imu[0]:.9g}", f"{gyro_imu[1]:.9g}", f"{gyro_imu[2]:.9g}",
                str(mag_new), f"{mag_imu[0]:.9g}", f"{mag_imu[1]:.9g}", f"{mag_imu[2]:.9g}",
                str(baro_new), f"{p_pa:.9g}", f"{temp_c:.9g}",
                "0", "0", "0", "0", "0",
                cmds,
            ])
            ser.write((row_str + "\n").encode())
            reply = usb_stream.read_line(ser, 2.0, buf)
            if reply is None or reply.startswith("!ERR"):
                errors += 1
                print(f"!ERR or timeout at step {step_idx}: {reply}", file=sys.stderr)
                if errors >= 5:
                    break
                step_idx += 1
                continue

            fields = reply.split(",")
            total_steps += 1
            st_val = fields[col_idx["state"]]
            if not summary_states or summary_states[-1][1] != st_val:
                summary_states.append((t_sim, st_val))

            mode_val = int(fields[col_idx["mode"]])
            cmd = np.array([float(fields[col_idx[f"cmd{i}"]]) for i in range(4)], dtype=float)

            err_vec = attitude_error(rot, reference)
            alt_agl = float(state[2] - atm.elevation)
            max_alt = max(max_alt, alt_agl)
            spd_true = float(np.linalg.norm(state[3:6]))

            writer.writerow(fields + [
                phase, f"{t_flight:.5f}", f"{alt_agl:.3f}", f"{spd_true:.3f}",
                f"{math.degrees(err_vec[2]):.3f}", f"{math.degrees(err_vec[0]):.3f}",
                f"{math.degrees(err_vec[1]):.3f}", f"{math.degrees(omega_sim[2]):.3f}",
                f"{math.degrees(omega_sim[0]):.3f}", f"{math.degrees(omega_sim[1]):.3f}",
                str(true_sign), f"{true_r_rev:.3f}",
                *(f"{math.degrees(a):.3f}" for a in actual),
            ])

            if phase == "flight":
                if mode_val == 2:
                    actuators.set_command(cmd, t_flight)
                    ctrl_rows.append((t_flight, alt_agl, spd_true, err_vec, omega_sim, cmd, true_sign))
                else:
                    actuators.set_command(np.zeros(4), t_flight)

                # Propagate 1 step via RK4
                aero._skip_diag = True
                try:
                    dist_traveled = float(np.linalg.norm(state[:3] - r_launch))
                    if on_rail and dist_traveled >= effective_rail:
                        on_rail = False
                        if pending_rail_rate:
                            state[10:13] = off_rail_rate
                            pending_rail_rate = False
                    k1, _, _ = eval_rhs_and_sf(t_flight, state, actual, on_rail)
                    k2, _, _ = eval_rhs_and_sf(t_flight + 0.5 * dt, state + 0.5 * dt * k1, actual, on_rail)
                    k3, _, _ = eval_rhs_and_sf(t_flight + 0.5 * dt, state + 0.5 * dt * k2, actual, on_rail)
                    k4, _, _ = eval_rhs_and_sf(t_flight + dt, state + dt * k3, actual, on_rail)
                    state = state + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
                    state[6:10] /= np.linalg.norm(state[6:10])
                finally:
                    aero._skip_diag = False

                flight_k += 1
                if (not on_rail and state[5] < 0.0) or (t_flight >= args.duration):
                    apogee_reached = not on_rail and state[5] < 0.0
                    break

            step_idx += 1

    ser.close()
    took = time.monotonic() - t_wall0
    state_names = ["Init", "PreFlight", "Boost", "Control", "Coast", "Chute", "Land"]
    print(f"Closed-loop HITL complete: {total_steps} cycles in {took:.2f} s ({total_steps / took:.0f} rows/s), errors={errors}")
    print("States: " + ", ".join(f"{state_names[int(s)]} @ {t:.2f} s" for t, s in summary_states))
    print(f"Apogee reached={apogee_reached}, max_alt={max_alt:.2f} m, control_cycles={len(ctrl_rows)}")
    if ctrl_rows:
        peak_cmd = max(np.max(np.abs(c[5])) for c in ctrl_rows)
        last = ctrl_rows[-1]
        print(f"Peak board command: {math.degrees(peak_cmd):.2f} deg")
        print(f"End of Control (t={last[0]:.2f}s, alt={last[1]:.1f}m, v={last[2]:.1f}m/s): "
              f"roll_err={math.degrees(last[3][2]):+.2f} deg, pitch_err={math.degrees(last[3][0]):+.2f} deg, "
              f"yaw_err={math.degrees(last[3][1]):+.2f} deg, p={math.degrees(last[4][2]):+.2f} deg/s")
    print(f"Saved full HITL log to {args.output}")


if __name__ == "__main__":
    main()
