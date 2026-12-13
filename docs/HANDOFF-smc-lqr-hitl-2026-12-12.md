# Canards Flight Software — SMC + Updated LQR & HITL Handoff

- **Date**: 2026-12-12
- **Repo / Branch**: `canards`, branch `smc-lqr` (branched from `origin/mikayla` at `b6d8526`; submodules `board` and `lib/LoRaE22` initialized)
- **Simulation Source**: `voyager-controller-rocketpy` (`6DOF-Emperical-Roll-Reversal`, commit `7264416` + `scripts/export_canards_smc_lqr.py`)
- **Status**: Firmware builds cleanly (`marsv21` `SUCCESS`, `RAM: 10.1%`, `Flash: 8.4%`). Waiting on USB-A-to-USB-C data cable + servo power for flashing and HITL.

---

## 1. What Changed on `smc-lqr`

### A. Table Export from `voyager-controller-rocketpy`
- Added [`voyager-controller-rocketpy/scripts/export_canards_smc_lqr.py`](../../voyager-controller-rocketpy/scripts/export_canards_smc_lqr.py), which reads `configs/control_smc.yaml` and `configs/vehicle_redesigned_j615.yaml` and generates `src/AttitudeControl/smc_lqr_table.h`.
- Generated at **`208.0 Hz`** (matching `LiveSensorSource::kImuOdrHz`), `alt = 100.0 m`, post-burnout mass/inertia (`t_mass = 1.25 s`), `servo tau = 0.030 s`, across `21` speed rows (`15.0` to `115.0 m/s` in `5.0 m/s` steps):
  - Pitch/yaw LQR gains `(k_angle_py, k_rate_py, k_servo_py)`
  - Deflection-zero roll damping `roll_damping_a = -D_roll / I_roll` (`[1/s]`)
  - Nominal roll effectiveness `roll_eff_b = sum(M_roll) / I_roll` (`[1/s^2]`)

### B. Hybrid Controller & Online Sign Identifier (`src/AttitudeControl/`)
- **`src/AttitudeControl/AttitudeController.h`**:
  - Added `uint64_t timeUs = 0` to `AttitudeControlInput` (used by stateful controllers).
  - Added virtual `reset()` hook (default no-op so `LqrAttitudeController` and `FakeAttitudeController` stay unchanged).
- **`src/AttitudeControl/SignIdentifier.h`, `.cpp`**:
  - Heap-free fixed-ring-buffer (`kMaxSamples = 160`) port of `voyager-controller-rocketpy/src/rollsim/sign_identifier.py` (Mirzaei Eq. 4).
  - Uses `double` timestamps (`timeUs * 1e-6`) and trapezoidal integration over `windowS = 0.1554067 s` with excitation, residual, effectiveness (`minEffectiveness = 30.0`), disturbance bound (`7.5 rad/s^2`), persistence (`0.05678 s`), and dwell (`0.17843 s`) gates.
- **`src/AttitudeControl/SmcLqrAttitudeController.h`, `.cpp`**:
  - **Roll**: `MirzaeiSMC` (`C = 8.4`, `U = 9.5 deg`, `eps = 8.2`, roll error clamped at `±65.0 deg`).
  - **Pitch & Yaw**: gain-scheduled discrete LQR (`vPitch`, `vYaw` with servo-state feedback).
  - **Mixing & Saturation**: uniform proportional scaling across all 4 canards (`raw[0..3] = {vRoll - vPitch, vRoll - vYaw, vRoll + vPitch, vRoll + vYaw}`) inside `canardLimitRad` (replaces `LqrAttitudeController`'s roll-priority scaling).
  - **Frame & Layout**: body frame `[x=roll (+nose), y=pitch, z=yaw]`; canards `0..3` at `+y, +z, -y, -z` (`CH1, CH3, CH4, CH2`). Axisymmetric `I_y == I_z` gives zero Euler gyroscopic roll coupling.

### C. Flight Wiring & Limits
- **`src/Subsystems/Canards/Canards.cpp`**: passes `in.timeUs = cycle.timeUs` and calls `attitudeController_.reset()` whenever unpowered, disabled, locked out, cut off, or outside `StateId::Control`.
- **`src/main.cpp`**: switched `controller` from `LqrAttitudeController` to `SmcLqrAttitudeController(FlightConfig::kCanardLimitRad)`.
- **`include/FlightConfig.h`**: raised `kCanardLimitRad` from `4.0 deg` to **`7.5 deg`** (matching `kGroundTestLimitRad`).
  - *Note*: in 6-DOF simulation (`control_smc.yaml`), `4.0 deg` loses SMC roll authority (`+138.67 deg` final error), `7.5 deg` converges to `0.00 deg` (`26.23 deg` transient after `t=3 s`), and `13.29 deg` converges with `0.25 deg` max error after `t=3 s`.
- **`test/test_smc_lqr/test_smc_lqr.cpp`**: added Unity unit tests covering table validity, pitch/yaw LQR equivalence at `70 m/s`, uniform saturation ratio preservation, roll-reversal detection + sign flip, and non-finite input rejection.

---

## 2. Verification Done So Far

| Check | Result | Notes |
|---|---|---|
| `pio run -d canards -e marsv21` | **PASS** | `RAM: 10.1% (52864 B)`, `Flash: 8.4% (175428 B)` |
| `arm-none-eabi-g++ -std=c++17 -Wall -Wextra -Werror -fsyntax-only` | **PASS** | Clean on `SignIdentifier.cpp`, `SmcLqrAttitudeController.cpp`, `test_smc_lqr.cpp`, and (with `-Wno-unused-variable`) `test_canards.cpp`, `test_flight.cpp`, `test_attitude_control.cpp` |
| `pio test -d canards -e native` | **Not run on this host** | Windows host has no `gcc`/`g++` on `PATH`; needs MinGW/WSL/macOS/Linux to execute unit tests |
| USB / DFU hardware connection | **Pending** | Board did not enumerate over the initial USB-C-to-USB-C cables (`pio device list` showed only Bluetooth `COM3`/`COM4`; `dfu-util -l` found no `0483:df11` / `0483:5740`) |

---

## 3. Next Steps When USB Cable & Servos Are Ready

1. **Connect & Flash `marsv21`**:
   - Connect with a **USB-A to USB-C data cable** (bypasses USB-C CC resistor negotiation; connect DC/logic power first if board LEDs stay off on USB alone).
   - If the currently flashed sketch doesn't expose `SerialUSB`, hold `BOOT0` and tap `RESET` to enter DFU (`0483:df11`).
   - Flash: `~/.platformio/penv/Scripts/pio.exe run -d canards -e marsv21 -t upload`
2. **No-Servo USB Stream HITL (board only)**:
   - Run `tools/usb_stream.py stream <log.csv>` **without** `--servos` (keeps `StreamSession` output `nullptr`, discarding all servo writes).
   - Verify `state`, `mode`, `cmd0..3`, `cyc_max_us`, and `gates` in the streamed reply CSV.
3. **Powered-Servo Bench & HITL Checks**:
   - Before enabling `--servos` or running `Flight` mode with actuators connected:
     - Confirm whether physical canard linkage clearance allows bumping `kCanardLimitRad`, `kGroundTestLimitRad`, and `VehicleConfig::kServoConfig` `minAngle`/`maxAngle` (currently `±10 deg`) up to `control_smc.yaml`'s `13.29 deg` / `15 deg`.
     - Verify `VehicleConfig::kServoConfig` `canardSign` (`{1,1,1,1}` `PLACEHOLDER`) and bench-tune servo PID gains (currently `0`).
   - Run `pio test -e native` on a machine with `gcc`/`g++` before flying.
