#pragma once

// Facts about this airframe and this board's wiring that the flight logic
// needs: sensor mount maps, servo calibration and the canard -> channel map
// (docs/HANDOFF-flight-skeleton-2026-11-20.md, sections 5, 8.1, 8.2, 8.3).
//
// PLACEHOLDER RULE: every value that is not confirmed is tagged with the word
// PLACEHOLDER on its line. List what is left before flight with
//     grep -n PLACEHOLDER include/
//
// No Arduino in this file. Pin numbers are not here: they live with the
// hardware code in lib/Actuators and lib/SensorSource.

#include "Frames.h"
#include "ServoControl/ServoConfig.h"

namespace VehicleConfig {

// --- Sensor mount maps: body = map * sensor --------------------------------
// Body frame: x out of the nose (lib/Frames/Frames.h).

// LSM6DSO32 (the IMU that flies; the ASM330 on this board is dead).
// Measured from gravity readings, determinant +1.
constexpr Mat3 kImuToBody = {{{0.0f, 0.0f, 1.0f}, {-1.0f, 0.0f, 0.0f}, {0.0f, -1.0f, 0.0f}}};

// LIS2MDL magnetometer.
constexpr Mat3 kMagToBody = {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}};  // PLACEHOLDER (EE / user): identity, not measured

// --- Canard layout -----------------------------------------------------------
// Canard i (controller numbering) sits a quarter turn * i from body +y towards
// body +z. Measured on the airframe: CH1 on +y, CH3 on +z, CH4 on -y, CH2 on
// -z. So canard 0..3 = CH1, CH3, CH4, CH2.
// CH1 -> CH3 is a quarter turn CLOCKWISE seen from the tail (confirmed by the
// user on the airframe, 2026-11-21).
// The map itself is `channelOfCanard` in kServoConfig below.

// --- Servo calibration, by SERVO CHANNEL (CH1..CH4) ---------------------------
// Bench values from 2026-11-20 (canard_bench `cal N`, Canards-Rocket
// src/canards/CanardConfig.h, uncommitted there). On every channel a longer
// pulse turns the canard anticlockwise seen from the tail, so us/deg is
// negative. The us/deg slope is a two-point measurement over about +/-2 deg.
//
// The rows are marked calibrated now that the canard numbering is
// confirmed. The zero angles were set by hand at neutral: re-check them after
// any reassembly.
//
// Servo PID gains are zero: nothing has been tuned, so a calibrated channel
// runs open loop on its calibration.
//
constexpr ServoConfig kServoConfig = {
    // channels: kp ki kd  zeroAngle direction centerPulseUs usPerDeg  minAngle maxAngle  minPulseUs maxPulseUs  calibrated
    {
        {0.0f, 0.0f, 0.0f, 106.803f, 1.0f, 1477.3f, -18.59f, -15.0f, 15.0f, 1198.4f, 1756.2f, true},   // CH1, +y (20-pt +-15 deg fit, 2026-12-12)
        {0.0f, 0.0f, 0.0f, 33.530f,  1.0f, 1386.3f, -18.98f, -15.0f, 15.0f, 1101.7f, 1670.9f, true},   // CH2, -z (20-pt +-15 deg fit, 2026-12-12)
        {0.0f, 0.0f, 0.0f, 286.039f, 1.0f, 1451.3f, -20.13f, -15.0f, 15.0f, 1149.3f, 1753.3f, true},   // CH3, +z (20-pt +-15 deg fit, 2026-12-12)
        {0.0f, 0.0f, 0.0f, 342.923f, 1.0f, 1487.3f, -20.06f, -15.0f, 15.0f, 1186.4f, 1788.2f, true},   // CH4, -y (20-pt +-15 deg fit, 2026-12-12)
    },
    {0, 2, 3, 1},              // channelOfCanard: CH1, CH3, CH4, CH2 (confirmed)
    {1.0f, 1.0f, 1.0f, 1.0f},  // canardSign  PLACEHOLDER (GNC): check each canard with the ground test
    0.010f,                    // servoLoopPeriodS: the encoder position loop runs at 100 Hz
    0.0304f,                   // servoModelTauS: 30.4 ms bench-measured tau (servo_bench_2026-12-12.json)
};

}  // namespace VehicleConfig
