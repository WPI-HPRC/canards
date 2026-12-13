#pragma once

// Online roll-effectiveness sign identifier (Mirzaei Eq. 4) with excitation,
// residual, persistence, and dwell gates.
//
// Ported from voyager-controller-rocketpy/src/rollsim/sign_identifier.py.
// No Arduino, no heap, fixed-capacity sliding window.

#include <cstddef>

struct SignIdentifierConfig {
  double windowS = 0.15540673670313643;
  double minIntegral = 0.0015;
  double minResidual = 0.045668312705736444;
  double persistenceS = 0.056784152965680054;
  double dwellS = 0.17842757071557569;
  double staleAfterS = 0.5;
  double minEffectiveness = 30.0;
  double disturbanceBound = 7.5;
};

struct SignEstimate {
  int sign = 1;
  int candidate = 0;
  bool informative = false;
  bool confirmed = false;
  bool stale = true;
  bool switched = false;
  double residual = 0.0;
  double integral = 0.0;
  double effectiveness = 0.0;
  bool lowAuthority = false;
};

class SignIdentifier {
 public:
  // Enough for > 1000 Hz over a ~0.16 s window (208 Hz needs ~33 samples).
  static constexpr size_t kMaxSamples = 160;

  explicit SignIdentifier(const SignIdentifierConfig& config = SignIdentifierConfig{},
                          int nominalSign = 1);

  void reset(int nominalSign = 1);
  void resetEvidence();
  void force(int sign, double timeS);

  // Processes one sample. Returns the updated sign estimate.
  // Backwards timestamps are rejected (returns current estimate unswitched).
  SignEstimate update(double timeS, double rate, double actualDeflection, double damping,
                      bool enabled = true, double noiseMargin = 0.0,
                      double knownAcceleration = 0.0, bool allowSwitch = true);

  int sign() const { return sign_; }
  double lastSwitchS() const { return lastSwitchS_; }
  const SignIdentifierConfig& config() const { return config_; }
  bool configValid() const { return configValid_; }

 private:
  struct Sample {
    double t = 0.0;
    double p = 0.0;
    double delta = 0.0;
    double a = 0.0;
    double known = 0.0;
  };

  void pushSample(const Sample& s);
  void popOldest();
  const Sample& sampleAt(size_t index) const;

  SignIdentifierConfig config_;
  bool configValid_ = false;
  int nominalSign_ = 1;
  int sign_ = 1;

  Sample ring_[kMaxSamples] = {};
  size_t head_ = 0;
  size_t count_ = 0;

  bool haveLastSwitch_ = false;
  double lastSwitchS_ = 0.0;
  bool haveLastValid_ = false;
  double lastValidS_ = 0.0;
  int pendingSign_ = 0;
  double pendingSinceS_ = 0.0;
  bool confirmed_ = false;
  SignEstimate lastEstimate_;
};
