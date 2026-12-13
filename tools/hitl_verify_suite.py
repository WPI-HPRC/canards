#!/usr/bin/env python3
"""HITL verification suite on the MARS board over USB stream (`mode stream servos`):
  1. Parity check vs Python 6-DOF (0.20 deg cant + 5.0 m/s crosswind + gust)
  2. IMU-step -> cmd/pulse pipeline delay check
  3. Forced L_delta_a sign reversal + R_rev=1.0 dead-zone recovery check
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
from rollsim.attitude_controller import AttitudeController, CanardActuators
from rollsim.attitude_model import RotationalPlant, attitude_error
from rollsim.flight_6dof import _DeflectionHistory, _cross3, _euler313_to_quat_xyzw, _quat_to_rotmat
from rollsim.propulsion import PropulsionModel
from rollsim.vehicle import load_vehicle

import usb_stream

INPUT_HEADER = usb_stream.INPUT_HEADER
ARM_CMDS = "0:-1:0|2:-1:0"
MAG_ENU_UT = np.array([0.0, 20.0, -45.0], dtype=float)


def sim_body_to_imu(v_sim: np.ndarray) -> np.ndarray:
    return np.array([-float(v_sim[0]), -float(v_sim[1]), float(v_sim[2])], dtype=float)


def fc_quat_to_rot(qw: float, qx: float, qy: float, qz: float) -> Rotation:
    """Convert FC Hamilton [w,x,y,z] (body_fc=[roll,pitch,yaw] -> NED) to SciPy Rotation."""
    return Rotation.from_quat([qx, qy, qz, qw])


def open_stream(port, no_reset: bool, servos: bool):
    mode_line = "mode stream" + (" servos" if servos else "")
    ser = usb_stream.connect(port, mode_line, no_reset)
    buf = bytearray()
    end = time.monotonic() + usb_stream.READY_TIMEOUT_S
    while True:
        line = usb_stream.read_line(ser, max(0.0, end - time.monotonic()), buf)
        if line is None:
            raise SystemExit("Timed out waiting for '# stream ready'")
        if line.strip() == usb_stream.READY_LINE:
            break
    ser.write((INPUT_HEADER + "\n").encode())
    hdr = usb_stream.read_line(ser, 2.0, buf)
    if hdr is None or hdr.startswith("!ERR"):
        raise SystemExit(f"Bad header reply: {hdr}")
    cols = hdr.split(",")
    return ser, buf, cols, {name: i for i, name in enumerate(cols)}


def send_row(ser, buf, t_us, sf_imu, gyro_imu, mag_new, mag_imu, baro_new, p_pa, temp_c, cmds=""):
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
        raise RuntimeError(f"Stream error at t_us={t_us}: {reply}")
    return reply.split(",")


def pad_and_align(ser, buf, col_idx, rate=208.0, pad_s=15.5, q0=None):
    dt = 1.0 / rate
    period_us = int(round(1e6 / rate))
    pad_steps = int(round(pad_s * rate))
    arm_step = int(round(0.5 * rate))
    t0_us = 1_000_000
    rot = Rotation.from_quat(q0) if q0 is not None else Rotation.identity()
    sf_imu = sim_body_to_imu(rot.inv().apply([0.0, 0.0, 9.80665]))
    gyro_imu = np.zeros(3)
    mag_imu = sim_body_to_imu(rot.inv().apply(MAG_ENU_UT))
    for k in range(pad_steps):
        t_us = t0_us + k * period_us
        cmds = ARM_CMDS if k == arm_step else ""
        fields = send_row(ser, buf, t_us, sf_imu, gyro_imu,
                          1 if k % 2 == 0 else 0, mag_imu,
                          1 if k % 2 == 0 else 0, 101325.0, 20.0, cmds)
    return t0_us + pad_steps * period_us, period_us, fields


def run_parity_cant_flight(args):
    """6-DOF closed-loop HITL with 0.20 deg tail-fin cant + 5 m/s crosswind + Python parity check."""
    print("\n=== TEST A: 0.20 deg Cant + Crosswind 6-DOF HITL & Controller Parity ===", flush=True)
    cfg = replace(load_attitude_control(HPRC_DIR / "voyager-controller-rocketpy/configs/control_smc.yaml"), rate=args.rate)
    veh_path = HPRC_DIR / "voyager-controller-rocketpy/configs/vehicle_redesigned_j615.yaml"
    veh = load_vehicle(veh_path)
    veh = {
        **veh,
        "environment": {**veh["environment"], "wind_u": 5.0, "wind_v": 0.0},
        "fins": {**veh["fins"], "cant_angle": 0.20},
    }
    atm = Atmosphere.from_vehicle(veh)
    prop = PropulsionModel(veh, base_path=veh_path.parent)
    aero = AeroSynthesisModel(veh, base_path=veh_path.parent)

    dt = 1.0 / args.rate
    flight_cfg = veh["flight"]
    rail_len = float(flight_cfg["rail_length"])
    upper_btn = float(veh.get("rail_buttons", {}).get("upper_button_position", 0.0))
    effective_rail = max(0.0, rail_len - abs(prop.nozzle_pos - upper_btn))
    psi_init = -math.radians(float(flight_cfg.get("heading", 0.0)))
    theta_init = math.radians(float(flight_cfg.get("inclination", 90.0)) - 90.0)
    phi_init = math.radians(float(veh.get("rail_buttons", {}).get("angular_position", 0.0)))
    q0 = _euler313_to_quat_xyzw(phi_init, theta_init, psi_init)
    r_launch = np.array([0.0, 0.0, atm.elevation], dtype=float)
    state = np.r_[r_launch, np.zeros(3), q0, np.zeros(3)]
    off_rail_rate = np.deg2rad([10.0, -8.0, 25.0])
    pending_rail_rate = True
    on_rail = effective_rail > 0.0

    lat_rad = math.radians(atm.latitude)
    w_earth = np.array([0.0, 7.292115e-5 * math.cos(lat_rad), 7.292115e-5 * math.sin(lat_rad)], dtype=float)
    actuators = CanardActuators(cfg.actuator)
    delay_buf = _DeflectionHistory()

    # Parallel Python AttitudeController fed the exact same Control-state inputs the board sees!
    py_ctrl = AttitudeController(cfg, mode="fixed", seed=0)
    py_ctrl_ref = None
    # Note: firmware uses ServoControl's 30ms first-order model when enc_ok=0
    fw_servo_model = np.zeros(4)
    fw_keep = math.exp(-dt / 0.030)

    def eval_rhs(t, y, delta_held, rail_active):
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
            acc = a_rail * axial_world if (a_rail > 0.0 or float(np.dot(vel, vel)) > 0.0) else np.zeros(3)
            sf_body = kt_mat @ np.array([0.0, 0.0, at.gravity]) + (np.array([0.0, 0.0, a_rail]) if (a_rail > 0.0 or float(np.dot(vel, vel)) > 0.0) else np.zeros(3))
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
        t04 = f_thrust - ms.total_mass * r_cm_ddot_vec - 2.0 * ms.mass_flow_rate * r_cm_dot_vec + ms.mass_flow_accel * (r_noz_vec - r_cm_vec)
        t05 = ms.mass_flow_rate * ms.nozzle_gyration - ms.inertia_cdm_dot
        t20 = _cross3(_cross3(omega, t00), omega) + _cross3(omega, t03) + t04 + weight_body + f_aero
        t21 = _cross3(ms.inertia_cdm * omega, omega) + t05 * omega - _cross3(weight_body, r_cm_vec) + m_aero_cdm
        w_dot = (t21 + _cross3(t20, r_cm_vec)) / ms.inertia_cm
        v_dot = k_mat @ (t20 / ms.total_mass + _cross3(r_cm_vec, w_dot)) - 2.0 * _cross3(w_earth, vel)
        qx, qy, qz, qw = qn
        out = np.empty(13, dtype=float)
        out[0:3] = vel; out[3:6] = v_dot
        out[6] = 0.5 * (qw * omega[0] + qy * omega[2] - qz * omega[1])
        out[7] = 0.5 * (qw * omega[1] - qx * omega[2] + qz * omega[0])
        out[8] = 0.5 * (qw * omega[2] + qx * omega[1] - qy * omega[0])
        out[9] = 0.5 * (-qx * omega[0] - qy * omega[1] - qz * omega[2])
        out[10:13] = w_dot
        return out, (f_thrust + f_aero) / ms.total_mass, diag

    ser, buf, cols, ci = open_stream(args.port, args.no_reset, args.servos)
    t_us, period_us, _ = pad_and_align(ser, buf, ci, rate=args.rate, pad_s=15.5, q0=q0)

    out_path = CANARDS_DIR / "logs" / "hitl_parity_cant020.csv"
    max_cmd_diff = 0.0
    max_sigma_diff = 0.0
    max_delta_diff = 0.0
    fw_switches = 0
    py_switches = 0
    prev_fw_sign = None
    prev_py_sign = None
    ctrl_count = 0

    with open(out_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols + ["py_cmd0", "py_cmd1", "py_cmd2", "py_cmd3", "py_sigma", "py_hat_s",
                           "py_delta_roll", "py_alloc_scale", "true_sign", "true_r_rev"])
        k = 0
        while True:
            t_f = k * dt
            actual = actuators.advance(t_f)
            delay_buf.push(t_f, actual)
            rot = Rotation.from_quat(state[6:10])
            at = atm.state(float(state[2]))
            omega_sim = state[10:13]
            mag_sim = rot.inv().apply(MAG_ENU_UT)
            aero._skip_diag = False
            _, sf_sim, diag = eval_rhs(t_f, state, actual, on_rail)
            true_sign = int(np.sign(diag["factor"] * diag["ratio"])) if diag else 1
            true_r_rev = float(diag["r_rev"]) if diag else 0.0

            fields = send_row(ser, buf, t_us, sim_body_to_imu(sf_sim), sim_body_to_imu(omega_sim),
                              1 if k % 2 == 0 else 0, sim_body_to_imu(mag_sim),
                              1 if k % 2 == 0 else 0, at.pressure, at.temperature - 273.15)
            t_us += period_us

            mode_val = int(fields[ci["mode"]])
            fw_cmd = np.array([float(fields[ci[f"cmd{i}"]]) for i in range(4)], dtype=float)
            fw_sigma = float(fields[ci["smc_sigma"]])
            fw_sign = int(fields[ci["hat_s"]])
            fw_delta = float(fields[ci["delta_roll"]])
            fw_scale = float(fields[ci["alloc_scale"]])

            py_cmd = np.zeros(4); py_sigma = 0.0; py_sign = 1; py_delta = 0.0; py_scale = 1.0
            if int(fields[ci["state"]]) == 3 and mode_val == 2:
                # Reconstruct exact attitudeError in Python from FC's logged quaternion!
                qw, qx, qy, qz = (float(fields[ci[q]]) for q in ("qw", "qx", "qy", "qz"))
                # FC quaternion rotates body_fc=[roll,pitch,yaw] -> NED.
                r_fc = Rotation.from_quat([qx, qy, qz, qw])
                if py_ctrl_ref is None:
                    # verticalReference(r_fc) in NED: shortest rotation taking nose=r_fc*(1,0,0) to up=(0,0,-1)
                    n = r_fc.apply([1.0, 0.0, 0.0])
                    u = np.array([0.0, 0.0, -1.0])
                    c_dot = float(np.dot(n, u))
                    ax = np.cross(n, u)
                    one_plus_c = (1.0 + c_dot) if c_dot >= 0 else float(np.dot(ax, ax) / (1.0 - c_dot))
                    swing = np.array([ax[0], ax[1], ax[2], one_plus_c])
                    swing /= np.linalg.norm(swing)
                    py_ctrl_ref = Rotation.from_quat(swing) * r_fc
                err_fc = (py_ctrl_ref.inv() * r_fc).as_rotvec()  # [roll, pitch, yaw]
                err_sim = np.array([err_fc[1], err_fc[2], err_fc[0]])
                spd_fc = float(fields[ci["speed"]])
                # Plant snapshot at post-burnout 1.25s, alt=100m (matches smc_lqr_table.h)
                at_nom = atm.state(100.0)
                ms_nom = prop.state(1.25)
                nom = aero.passive_and_nominal(spd_fc / at_nom.speed_of_sound, spd_fc, at_nom.density, ms_nom.cg)
                plant_nom = RotationalPlant(
                    inertia=ms_nom.inertia_cm, stiffness=nom["stiffness"], damping=nom["damping"],
                    moment_matrix=nom["moment_matrix"], force_matrix=nom["force_matrix"],
                    dynamic_pressure=0.5 * at_nom.density * spd_fc ** 2, speed=spd_fc, cg=ms_nom.cg,
                )
                # Force Python to schedule at exact current speed every step for table parity
                py_ctrl.design = None
                py_cmd, py_row = py_ctrl.step(
                    int(fields[ci["flight_us"]]) * 1e-6, err_sim, omega_sim, fw_servo_model, plant_nom, enabled=True
                )
                py_sigma = float(py_row["smc_sigma"])
                py_sign = int(py_row["sign"])
                py_delta = float(py_row["delta"])
                py_scale = float(py_row["allocation_scale"])

                ctrl_count += 1
                max_cmd_diff = max(max_cmd_diff, float(np.max(np.abs(fw_cmd - py_cmd))))
                max_sigma_diff = max(max_sigma_diff, abs(fw_sigma - py_sigma))
                max_delta_diff = max(max_delta_diff, abs(fw_delta - py_delta))
                if prev_fw_sign is not None and fw_sign != prev_fw_sign:
                    fw_switches += 1
                if prev_py_sign is not None and py_sign != prev_py_sign:
                    py_switches += 1
                prev_fw_sign, prev_py_sign = fw_sign, py_sign

            # Advance firmware servo model copy to match ServoControl::command
            fw_servo_model = fw_keep * fw_servo_model + (1.0 - fw_keep) * (fw_cmd if mode_val == 2 else np.zeros(4))

            w.writerow(fields + [*py_cmd, py_sigma, py_sign, py_delta, py_scale, true_sign, true_r_rev])

            actuators.set_command(fw_cmd if mode_val == 2 else np.zeros(4), t_f)
            aero._skip_diag = True
            try:
                dist = float(np.linalg.norm(state[:3] - r_launch))
                if on_rail and dist >= effective_rail:
                    on_rail = False
                    if pending_rail_rate:
                        state[10:13] = off_rail_rate
                        pending_rail_rate = False
                k1, _, _ = eval_rhs(t_f, state, actual, on_rail)
                k2, _, _ = eval_rhs(t_f + 0.5 * dt, state + 0.5 * dt * k1, actual, on_rail)
                k3, _, _ = eval_rhs(t_f + 0.5 * dt, state + 0.5 * dt * k2, actual, on_rail)
                k4, _, _ = eval_rhs(t_f + dt, state + dt * k3, actual, on_rail)
                state = state + (dt / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
                state[6:10] /= np.linalg.norm(state[6:10])
            finally:
                aero._skip_diag = False
            k += 1
            if (not on_rail and state[5] < 0.0) or t_f >= 9.0:
                break

    ser.close()
    print(f"Parity Control cycles: {ctrl_count}")
    print(f"  max |fw_cmd - py_cmd|     = {max_cmd_diff:.6e} rad ({math.degrees(max_cmd_diff):.4f} deg)")
    print(f"  max |fw_sigma - py_sigma| = {max_sigma_diff:.6e} rad/s")
    print(f"  max |fw_delta - py_delta| = {max_delta_diff:.6e} rad")
    print(f"  SignIdentifier flips: fw={fw_switches}, py={py_switches}")
    print(f"  Saved to {out_path}")


def run_step_latency_and_reversal_deadzone(args):
    """Test B (pipeline step delay) & Test C (forced L_delta_a sign reversal + R_rev=1.0 dead-zone)."""
    print("\n=== TEST B & C: Pipeline Step Delay + Forced Sign-Flip & Dead-Zone Recovery ===", flush=True)
    ser, buf, cols, ci = open_stream(args.port, False, args.servos)
    t_us, period_us, _ = pad_and_align(ser, buf, ci, rate=args.rate, pad_s=15.5)
    dt = 1.0 / args.rate

    # Boost up to Control at >15.24 m AGL and ~65 m/s
    for k in range(300):
        t_f = k * dt
        sf = 8.0 * 9.80665 if t_f < 1.0 else 9.80665
        fields = send_row(ser, buf, t_us, [0.0, 0.0, sf], [0.0, 0.0, 0.0],
                          1 if k % 2 == 0 else 0, sim_body_to_imu(MAG_ENU_UT),
                          1 if k % 2 == 0 else 0, 101325.0 - 12.0 * min(40.0, 30.0 * t_f * t_f), 20.0)
        t_us += period_us
        if int(fields[ci["state"]]) == 3 and float(fields[ci["speed"]]) >= 60.0:
            break

    # 1. Pipeline delay test: 5 zero-rate Control cycles, then instantaneous +50 deg/s roll-rate step!
    print("  Pipeline step check (0 -> +50 deg/s roll rate):")
    for s in range(8):
        p_rad_s = 0.0 if s < 4 else math.radians(50.0)
        fields = send_row(ser, buf, t_us, [0.0, 0.0, 9.80665], [0.0, 0.0, p_rad_s],
                          s % 2, sim_body_to_imu(MAG_ENU_UT), s % 2, 100500.0, 20.0)
        if s in (3, 4, 5):
            print(f"    step={s} t_us={t_us} in_p={math.degrees(p_rad_s):5.1f} dps -> "
                  f"cmd0={math.degrees(float(fields[ci['cmd0']])):+.4f} deg, pulse0={fields[ci['pulse0']]} us")
        t_us += period_us

    # 2. Closed-loop scalar roll plant with scheduled R_rev(t), holding 1g axial so speed stays ~60 m/s:
    #    [0..1.0s] R_rev=0 (ratio=+1.0, cant=0.20 deg)
    #    [1.0..1.8s] R_rev=1.0 (ratio=0.0, dead-zone / low authority)
    #    [1.8..3.5s] R_rev=2.23 (ratio=-1.23, forced sign reversal)
    #    [3.5..4.3s] R_rev=1.0 (ratio=0.0, dead-zone return)
    #    [4.3..5.5s] R_rev=0 (ratio=+1.0, back to normal)
    p = math.radians(20.0)
    a = -11.95
    b_nom = 488.43
    cant_accel = b_nom * math.radians(0.20)
    delta_actual = 0.0
    keep = math.exp(-dt / 0.030)
    out_path = CANARDS_DIR / "logs" / "hitl_forced_reversal_deadzone.csv"

    switches = []
    deadzone_flips = 0
    prev_sign = None
    with open(out_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols + ["plant_ratio", "plant_p_dps"])
        for k in range(int(5.5 * args.rate)):
            t = k * dt
            if t < 1.0:
                ratio = 1.0
            elif t < 1.8:
                ratio = 0.0  # R_rev = 1.0 dead zone
            elif t < 3.5:
                ratio = -1.23  # R_rev = 2.23 forced sign reversal
            elif t < 4.3:
                ratio = 0.0  # R_rev = 1.0 dead zone return
            else:
                ratio = 1.0

            fields = send_row(ser, buf, t_us, [0.0, 0.0, 9.80665], [0.0, 0.0, p],
                              k % 2, sim_body_to_imu(MAG_ENU_UT), k % 2, 100500.0, 20.0)
            t_us += period_us
            hat_s = int(fields[ci["hat_s"]])
            cmd0 = float(fields[ci["cmd0"]])
            if prev_sign is not None and hat_s != prev_sign:
                switches.append((t, prev_sign, hat_s, ratio))
                if ratio == 0.0:
                    deadzone_flips += 1
            prev_sign = hat_s

            w.writerow(fields + [ratio, math.degrees(p)])
            # Advance scalar roll plant with 30 ms servo lag
            delta_actual = keep * delta_actual + (1.0 - keep) * cmd0
            p += dt * (a * p + b_nom * ratio * delta_actual + cant_accel)

    ser.close()
    print(f"  Sign switches observed: {switches}")
    print(f"  Dead-zone (R_rev=1.0) flips: {deadzone_flips}")
    print(f"  Final hat_s={prev_sign}, final p={math.degrees(p):+.2f} dps")
    print(f"  Saved to {out_path}")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--port")
    p.add_argument("--no-reset", action="store_true")
    p.add_argument("--servos", action="store_true")
    p.add_argument("--rate", type=float, default=208.0)
    p.add_argument("--only", choices=("all", "parity", "reversal"), default="all")
    args = p.parse_args()
    if args.only in ("all", "parity"):
        run_parity_cant_flight(args)
    if args.only in ("all", "reversal"):
        run_step_latency_and_reversal_deadzone(args)


if __name__ == "__main__":
    main()
