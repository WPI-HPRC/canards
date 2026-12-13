// Unit tests for SignIdentifier and SmcLqrAttitudeController.

#include <unity.h>

#include <cmath>
#include <cstdint>
#include <limits>

#include "AttitudeControl/SignIdentifier.h"
#include "AttitudeControl/SmcLqrAttitudeController.h"
#include "AttitudeControl/smc_lqr_table.h"
#include "FlightConfig.h"
#include "Frames.h"

void setUp() {}
void tearDown() {}

namespace {

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInf = std::numeric_limits<float>::infinity();
constexpr float kDegToRad = FlightConfig::kDegToRad;

float largestAbs(const float a[4]) {
  float m = 0.0f;
  for (int i = 0; i < 4; ++i) m = std::fmax(m, std::fabs(a[i]));
  return m;
}

void test_flight_table_and_limit_are_valid() {
  SmcLqrAttitudeController ctrl(FlightConfig::kCanardLimitRad);
  TEST_ASSERT_TRUE(ctrl.valid());
  TEST_ASSERT_FLOAT_WITHIN(1e-7f, FlightConfig::kCanardLimitRad, ctrl.canardLimitRad());
  TEST_ASSERT_EQUAL_INT(1, ctrl.currentSign());

  AttitudeControlInput in;
  in.attitudeError = {0.0f, 0.0f, 0.0f};
  in.bodyRate = {0.0f, 0.0f, 0.0f};
  in.speed = 70.0f;
  in.timeUs = 1000000ull;

  float cmd[4] = {1.0f, 1.0f, 1.0f, 1.0f};
  TEST_ASSERT_TRUE(ctrl.compute(in, cmd));
  for (int i = 0; i < 4; ++i) TEST_ASSERT_FLOAT_WITHIN(1e-7f, 0.0f, cmd[i]);
}

void test_pitch_yaw_lqr_matches_python_design_at_70_mps() {
  // Use a large limit so nothing saturates, and zero roll state so vRoll == 0.
  SmcLqrAttitudeController ctrl(1.0f);
  TEST_ASSERT_TRUE(ctrl.valid());

  AttitudeControlInput in;
  in.attitudeError = {0.0f, 0.02f, -0.01f};
  in.bodyRate = {0.0f, 0.1f, -0.05f};
  in.canardAngle[0] = -0.01f;
  in.canardAngle[1] = 0.02f;
  in.canardAngle[2] = 0.01f;
  in.canardAngle[3] = -0.02f;
  in.speed = 70.0f;
  in.timeUs = 1000000ull;

  // At 70 m/s in smc_lqr_table.h: kAngle=1.646590, kRate=0.549985, kServo=0.188243.
  // (sigma[2]-sigma[0])/2 = 0.01, (sigma[3]-sigma[1])/2 = -0.02
  const float expectedVPitch = -(1.646590f * 0.02f + 0.549985f * 0.1f + 0.188243f * 0.01f);
  const float expectedVYaw = -(1.646590f * (-0.01f) + 0.549985f * (-0.05f) + 0.188243f * (-0.02f));

  float cmd[4] = {};
  TEST_ASSERT_TRUE(ctrl.compute(in, cmd));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -expectedVPitch, cmd[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -expectedVYaw, cmd[1]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, expectedVPitch, cmd[2]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, expectedVYaw, cmd[3]);
}

void test_uniform_saturation_scaling_preserves_axis_ratios() {
  const float limit = 0.10f;
  SmcLqrAttitudeController ctrl(limit);

  // Huge pitch error + modest roll error -> should scale all 4 commands uniformly.
  AttitudeControlInput in;
  in.attitudeError = {0.5f * kDegToRad, 10.0f * kDegToRad, -5.0f * kDegToRad};
  in.bodyRate = {0.0f, 0.0f, 0.0f};
  in.speed = 70.0f;
  in.timeUs = 1000000ull;

  float cmd[4] = {};
  TEST_ASSERT_TRUE(ctrl.compute(in, cmd));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, limit, largestAbs(cmd));

  // Differential pitch/yaw ratio must be preserved: (c2 - c0) / (c3 - c1) == e.y / e.z == -2.
  const float dp = cmd[2] - cmd[0];
  const float dy = cmd[3] - cmd[1];
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -2.0f, dp / dy);
}

void test_sign_identifier_detects_roll_reversal_and_flips_smc() {
  SmcLqrAttitudeController ctrl(1.0f);
  const double dtS = 1.0 / 208.0;
  double p = 0.0;
  // Simulate reversed plant: p_dot = a * p - b_nom * delta, at speed = 70 m/s
  // (a = -11.950245, b_nom = 488.43214).
  const double a = -11.950245;
  const double bTrue = -488.43214;
  const double delta = 0.08;  // positive common deflection causing negative roll accel

  bool switched = false;
  for (int k = 0; k < 120; ++k) {
    const uint64_t tUs = static_cast<uint64_t>(std::llround((1.0 + k * dtS) * 1e6));
    AttitudeControlInput in;
    in.attitudeError = {0.05f, 0.0f, 0.0f};
    in.bodyRate = {static_cast<float>(p), 0.0f, 0.0f};
    for (int c = 0; c < 4; ++c) in.canardAngle[c] = static_cast<float>(delta);
    in.speed = 70.0f;
    in.timeUs = tUs;

    float cmd[4] = {};
    TEST_ASSERT_TRUE(ctrl.compute(in, cmd));
    if (ctrl.lastEstimate().switched) switched = true;

    // Euler step of reversed roll plant.
    p += dtS * (a * p + bTrue * delta);
  }

  TEST_ASSERT_TRUE(switched);
  TEST_ASSERT_EQUAL_INT(-1, ctrl.currentSign());

  // Reset restores nominal sign +1.
  ctrl.reset();
  TEST_ASSERT_EQUAL_INT(1, ctrl.currentSign());
}

void test_non_finite_inputs_return_false_and_zero() {
  SmcLqrAttitudeController ctrl(FlightConfig::kCanardLimitRad);
  AttitudeControlInput in;
  in.attitudeError = {0.01f, 0.01f, 0.01f};
  in.bodyRate = {0.1f, 0.1f, 0.1f};
  in.speed = 60.0f;
  in.timeUs = 1000000ull;

  in.speed = kNaN;
  float cmd[4] = {1.0f, 1.0f, 1.0f, 1.0f};
  TEST_ASSERT_FALSE(ctrl.compute(in, cmd));
  for (int i = 0; i < 4; ++i) TEST_ASSERT_TRUE(cmd[i] == 0.0f);

  in.speed = 60.0f;
  in.bodyRate.x = kInf;
  cmd[0] = 0.5f;
  TEST_ASSERT_FALSE(ctrl.compute(in, cmd));
  for (int i = 0; i < 4; ++i) TEST_ASSERT_TRUE(cmd[i] == 0.0f);
}

}  // namespace

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_flight_table_and_limit_are_valid);
  RUN_TEST(test_pitch_yaw_lqr_matches_python_design_at_70_mps);
  RUN_TEST(test_uniform_saturation_scaling_preserves_axis_ratios);
  RUN_TEST(test_sign_identifier_detects_roll_reversal_and_flips_smc);
  RUN_TEST(test_non_finite_inputs_return_false_and_zero);
  return UNITY_END();
}
