#include "AttitudeControl/SmcLqrAttitudeController.h"

#include <cmath>

#include "AttitudeControl/smc_lqr_table.h"

namespace {

constexpr int kNumCanardsCtrl = 4;

SmcLqrConfig defaultConfig() {
  SmcLqrConfig cfg;
  cfg.smcC = gnc::smc_lqr::kSmcC;
  cfg.smcAmplitudeRad = gnc::smc_lqr::kSmcAmplitudeRad;
  cfg.smcBoundary = gnc::smc_lqr::kSmcBoundary;
  cfg.rollErrorLimitRad = gnc::smc_lqr::kRollErrorLimitRad;
  cfg.identifier.windowS = gnc::smc_lqr::kIdWindowS;
  cfg.identifier.minIntegral = gnc::smc_lqr::kIdMinIntegral;
  cfg.identifier.minResidual = gnc::smc_lqr::kIdMinResidual;
  cfg.identifier.persistenceS = gnc::smc_lqr::kIdPersistenceS;
  cfg.identifier.dwellS = gnc::smc_lqr::kIdDwellS;
  cfg.identifier.staleAfterS = gnc::smc_lqr::kIdStaleAfterS;
  cfg.identifier.minEffectiveness = gnc::smc_lqr::kIdMinEffectiveness;
  cfg.identifier.disturbanceBound = gnc::smc_lqr::kIdDisturbanceBound;
  return cfg;
}

float clampSymmetric(float value, float limit) {
  return value > limit ? limit : (value < -limit ? -limit : value);
}

bool configIsUsable(const SmcLqrConfig& c) {
  return std::isfinite(c.smcC) && c.smcC > 0.0f &&
         std::isfinite(c.smcAmplitudeRad) && c.smcAmplitudeRad > 0.0f &&
         std::isfinite(c.smcBoundary) && c.smcBoundary > 0.0f &&
         std::isfinite(c.rollErrorLimitRad) && c.rollErrorLimitRad > 0.0f;
}

bool tableIsUsable(const float (*table)[SmcLqrAttitudeController::kScheduleCols], int rows) {
  if (table == nullptr || rows < 2) return false;
  for (int row = 0; row < rows; ++row) {
    for (int col = 0; col < SmcLqrAttitudeController::kScheduleCols; ++col) {
      if (!std::isfinite(table[row][col])) return false;
    }
    if (row > 0 && !(table[row][0] > table[row - 1][0])) return false;
    // Nominal roll effectiveness b_nom (column 5) must be strictly positive.
    if (table[row][5] <= 0.0f) return false;
  }
  return true;
}

}  // namespace

SmcLqrAttitudeController::SmcLqrAttitudeController(
    const float (*table)[kScheduleCols], int rows, float canardLimitRad,
    const SmcLqrConfig& config)
    : table_(table),
      rows_(rows),
      canardLimitRad_(canardLimitRad),
      config_(config),
      identifier_(config.identifier, 1),
      valid_(tableIsUsable(table, rows) && std::isfinite(canardLimitRad) &&
             canardLimitRad > 0.0f && configIsUsable(config) && identifier_.configValid()) {
  lastEstimate_.sign = identifier_.sign();
}

SmcLqrAttitudeController::SmcLqrAttitudeController(float canardLimitRad)
    : SmcLqrAttitudeController(gnc::smc_lqr::kSchedule, gnc::smc_lqr::kScheduleRows,
                               canardLimitRad, defaultConfig()) {}

void SmcLqrAttitudeController::reset() {
  identifier_.reset(1);
  lastEstimate_ = SignEstimate{};
  lastEstimate_.sign = 1;
  lastSmcSigma_ = 0.0f;
  lastDiag_ = AttitudeControllerDiagnostics{};
}

void SmcLqrAttitudeController::lookupSchedule(float speed, float& kAngle, float& kRate,
                                              float& kServo, float& rollDampingA,
                                              float& rollEffB) const {
  int hi = 1;
  while (hi < rows_ - 1 && speed > table_[hi][0]) {
    ++hi;
  }
  const float* a = table_[hi - 1];
  const float* b = table_[hi];
  float t = (speed - a[0]) / (b[0] - a[0]);
  t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
  kAngle = a[1] + t * (b[1] - a[1]);
  kRate = a[2] + t * (b[2] - a[2]);
  kServo = a[3] + t * (b[3] - a[3]);
  rollDampingA = a[4] + t * (b[4] - a[4]);
  rollEffB = a[5] + t * (b[5] - a[5]);
}

bool SmcLqrAttitudeController::law(const AttitudeControlInput& in, float command[4]) {
  if (!valid_) return false;

  if (!isFinite(in.attitudeError) || !isFinite(in.bodyRate) || !std::isfinite(in.speed)) {
    return false;
  }
  for (int i = 0; i < kNumCanardsCtrl; ++i) {
    if (!std::isfinite(in.canardAngle[i])) return false;
  }

  float kAngle = 0.0f;
  float kRate = 0.0f;
  float kServo = 0.0f;
  float rollDampingA = 0.0f;
  float rollEffB = 0.0f;
  lookupSchedule(in.speed, kAngle, kRate, kServo, rollDampingA, rollEffB);

  const Vec3& e = in.attitudeError;
  const Vec3& w = in.bodyRate;
  const float* sigma = in.canardAngle;

  // 1. Update online roll-reversal sign identifier using actual/modelled common
  //    deflection (never unclipped pre-mixer command) and roll rate.
  const float commonActual = 0.25f * (sigma[0] + sigma[1] + sigma[2] + sigma[3]);
  const double timeS = static_cast<double>(in.timeUs) * 1e-6;
  lastEstimate_ = identifier_.update(timeS, static_cast<double>(w.x),
                                     static_cast<double>(commonActual),
                                     static_cast<double>(rollDampingA),
                                     /*enabled=*/true,
                                     /*noiseMargin=*/0.0,
                                     /*knownAcceleration=*/0.0,
                                     /*allowSwitch=*/true);

  // 2. Roll axis: Mirzaei (2018) Eq. (17) sliding-mode law.
  const float rollError = clampSymmetric(e.x, config_.rollErrorLimitRad);
  const float smcSigma = -(w.x + config_.smcC * rollError);
  lastSmcSigma_ = smcSigma;
  const float lhat = static_cast<float>(lastEstimate_.sign) * rollEffB;
  if (!std::isfinite(lhat) || std::fabs(lhat) < 1e-6f) return false;
  const float rho = std::fabs(rollEffB) * config_.smcAmplitudeRad;
  const float vRoll =
      ((std::fabs(rollDampingA) - config_.smcC) * w.x +
       rho * smcSigma / (std::fabs(smcSigma) + config_.smcBoundary)) /
      lhat;

  // 3. Pitch and yaw axes: gain-scheduled LQR.
  const float vPitch = -(kAngle * e.y + kRate * w.y + kServo * 0.5f * (sigma[2] - sigma[0]));
  const float vYaw = -(kAngle * e.z + kRate * w.z + kServo * 0.5f * (sigma[3] - sigma[1]));

  if (!std::isfinite(vRoll) || !std::isfinite(vPitch) || !std::isfinite(vYaw)) {
    return false;
  }

  // 4. Mix to the four canards and apply uniform proportional saturation scaling.
  const float raw[kNumCanardsCtrl] = {
      vRoll - vPitch,
      vRoll - vYaw,
      vRoll + vPitch,
      vRoll + vYaw,
  };

  float largest = 0.0f;
  for (int i = 0; i < kNumCanardsCtrl; ++i) {
    const float mag = std::fabs(raw[i]);
    if (mag > largest) largest = mag;
  }
  const float scale = (largest > canardLimitRad_) ? (canardLimitRad_ / largest) : 1.0f;

  for (int i = 0; i < kNumCanardsCtrl; ++i) {
    const float scaled = clampSymmetric(raw[i] * scale, canardLimitRad_);
    if (!std::isfinite(scaled)) return false;
    command[i] = scaled;
  }
  lastDiag_.smcSigma = smcSigma;
  lastDiag_.sign = static_cast<int8_t>(lastEstimate_.sign);
  lastDiag_.deltaRoll = commonActual;
  lastDiag_.allocationScale = scale;
  lastDiag_.idResidual = static_cast<float>(lastEstimate_.residual);
  lastDiag_.idIntegral = static_cast<float>(lastEstimate_.integral);
  lastDiag_.idEffectiveness = static_cast<float>(lastEstimate_.effectiveness);
  return true;
}

bool SmcLqrAttitudeController::compute(const AttitudeControlInput& in, float canardCommand[4]) {
  float command[kNumCanardsCtrl] = {0.0f, 0.0f, 0.0f, 0.0f};
  const bool ok = law(in, command);
  for (int i = 0; i < kNumCanardsCtrl; ++i) {
    canardCommand[i] = ok ? command[i] : 0.0f;
  }
  return ok;
}
