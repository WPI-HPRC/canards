#pragma once

// Hybrid attitude controller:
//   - Roll axis: Mirzaei (2018) Eq. (17) sliding-mode law with Eq. (4) online
//     roll-reversal sign identification (`SignIdentifier`).
//   - Pitch & Yaw axes: gain-scheduled discrete LQR (with servo state feedback).
//   - Saturation: uniform proportional scaling across all 4 canards inside
//     `canardLimitRad`.
//
// Ported from voyager-controller-rocketpy (configs/control_smc.yaml,
// src/rollsim/attitude_controller.py, src/rollsim/roll_laws.py).
//
// Body frame (lib/Frames/Frames.h): [x] roll (nose), [y] pitch, [z] yaw.
// Canard layout (0..3): +y, +z, -y, -z; positive deflection rolls about +x.
//
// No Arduino, no heap, no wall clock (time enters via AttitudeControlInput::timeUs).

#include "AttitudeControl/AttitudeController.h"
#include "AttitudeControl/SignIdentifier.h"

struct SmcLqrConfig {
  float smcC = 8.4f;
  float smcAmplitudeRad = 0.165806279f;   // 9.5 deg
  float smcBoundary = 8.2f;               // rad/s
  float rollErrorLimitRad = 1.13446401f;  // 65.0 deg
  SignIdentifierConfig identifier;
};

class SmcLqrAttitudeController final : public AttitudeController {
 public:
  static constexpr int kScheduleCols = 6;  // speed, k_angle_py, k_rate_py, k_servo_py, a_roll, b_roll

  // Flight controller using the generated table and parameters in smc_lqr_table.h.
  explicit SmcLqrAttitudeController(float canardLimitRad);

  // Custom schedule and config (for tests or alternate vehicles).
  // `table` must outlive this object.
  SmcLqrAttitudeController(const float (*table)[kScheduleCols], int rows, float canardLimitRad,
                             const SmcLqrConfig& config);

  void reset() override;
  bool compute(const AttitudeControlInput& in, float canardCommand[4]) override;
  AttitudeControllerDiagnostics diagnostics() const override { return lastDiag_; }

  bool valid() const { return valid_; }
  float canardLimitRad() const { return canardLimitRad_; }
  int currentSign() const { return identifier_.sign(); }
  const SignEstimate& lastEstimate() const { return lastEstimate_; }
  float lastSmcSigma() const { return lastSmcSigma_; }

 private:
  void lookupSchedule(float speed, float& kAngle, float& kRate, float& kServo,
                      float& rollDampingA, float& rollEffB) const;
  bool law(const AttitudeControlInput& in, float command[4]);

  const float (*table_)[kScheduleCols];
  int rows_;
  float canardLimitRad_;
  SmcLqrConfig config_;
  SignIdentifier identifier_;
  SignEstimate lastEstimate_;
  float lastSmcSigma_ = 0.0f;
  AttitudeControllerDiagnostics lastDiag_;
  bool valid_;
};
