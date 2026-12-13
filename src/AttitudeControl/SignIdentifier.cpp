#include "AttitudeControl/SignIdentifier.h"

#include <cmath>

namespace {

bool isConfigValid(const SignIdentifierConfig& c, int nominalSign) {
  if (nominalSign != 1 && nominalSign != -1) return false;
  if (!std::isfinite(c.windowS) || c.windowS <= 0.0) return false;
  if (!std::isfinite(c.staleAfterS) || c.staleAfterS <= 0.0) return false;
  const double nonNeg[] = {c.minIntegral, c.minResidual, c.persistenceS, c.dwellS,
                           c.minEffectiveness, c.disturbanceBound};
  for (double v : nonNeg) {
    if (!std::isfinite(v) || v < 0.0) return false;
  }
  return true;
}

}  // namespace

SignIdentifier::SignIdentifier(const SignIdentifierConfig& config, int nominalSign)
    : config_(config),
      configValid_(isConfigValid(config, nominalSign)),
      nominalSign_((nominalSign == -1) ? -1 : 1) {
  reset(nominalSign_);
}

void SignIdentifier::reset(int nominalSign) {
  nominalSign_ = (nominalSign == -1) ? -1 : 1;
  sign_ = nominalSign_;
  head_ = 0;
  count_ = 0;
  haveLastSwitch_ = false;
  lastSwitchS_ = 0.0;
  haveLastValid_ = false;
  lastValidS_ = 0.0;
  pendingSign_ = 0;
  pendingSinceS_ = 0.0;
  confirmed_ = false;
  lastEstimate_ = SignEstimate{};
  lastEstimate_.sign = sign_;
}

void SignIdentifier::resetEvidence() {
  head_ = 0;
  count_ = 0;
  pendingSign_ = 0;
}

void SignIdentifier::force(int sign, double timeS) {
  if ((sign != 1 && sign != -1) || !std::isfinite(timeS)) return;
  if (sign != sign_) {
    sign_ = sign;
    haveLastSwitch_ = true;
    lastSwitchS_ = timeS;
    pendingSign_ = 0;
  }
}

void SignIdentifier::pushSample(const Sample& s) {
  if (count_ == kMaxSamples) {
    popOldest();
  }
  const size_t idx = (head_ + count_) % kMaxSamples;
  ring_[idx] = s;
  ++count_;
}

void SignIdentifier::popOldest() {
  if (count_ == 0) return;
  head_ = (head_ + 1) % kMaxSamples;
  --count_;
}

const SignIdentifier::Sample& SignIdentifier::sampleAt(size_t index) const {
  return ring_[(head_ + index) % kMaxSamples];
}

SignEstimate SignIdentifier::update(double timeS, double rate, double actualDeflection,
                                    double damping, bool enabled, double noiseMargin,
                                    double knownAcceleration, bool allowSwitch) {
  if (!configValid_ || !std::isfinite(timeS) || !std::isfinite(rate) ||
      !std::isfinite(actualDeflection) || !std::isfinite(damping) ||
      !std::isfinite(noiseMargin) || !std::isfinite(knownAcceleration)) {
    SignEstimate bad;
    bad.sign = sign_;
    bad.confirmed = confirmed_;
    bad.stale = true;
    return bad;
  }

  if (count_ > 0) {
    const double lastT = sampleAt(count_ - 1).t;
    if (timeS < lastT) {
      SignEstimate out = lastEstimate_;
      out.switched = false;
      return out;
    }
    if (timeS == lastT) {
      SignEstimate out = lastEstimate_;
      out.switched = false;
      return out;
    }
  }

  const Sample cur{timeS, rate, actualDeflection, damping, knownAcceleration};
  pushSample(cur);

  const double cutoff = timeS - config_.windowS;
  while (count_ > 2 && sampleAt(1).t <= cutoff) {
    popOldest();
  }

  const bool staleBefore = !haveLastValid_ || (timeS - lastValidS_) > config_.staleAfterS;
  if (!enabled || count_ < 2 || sampleAt(0).t > cutoff + 1e-10) {
    pendingSign_ = 0;
    SignEstimate out;
    out.sign = sign_;
    out.confirmed = confirmed_;
    out.stale = staleBefore;
    lastEstimate_ = out;
    return out;
  }

  double integral = 0.0;
  double dampingIntegral = 0.0;
  for (size_t i = 0; i + 1 < count_; ++i) {
    const Sample& a = sampleAt(i);
    const Sample& b = sampleAt(i + 1);
    const double dt = b.t - a.t;
    const double left = (a.t > cutoff) ? a.t : cutoff;
    const double width = (b.t > left) ? (b.t - left) : 0.0;

    integral += width * a.delta;

    const double ap0 = a.a * a.p + a.known;
    const double ap1 = b.a * b.p + b.known;
    const double fraction = (left - a.t) / dt;
    const double apLeft = ap0 + fraction * (ap1 - ap0);
    dampingIntegral += width * 0.5 * (apLeft + ap1);
  }

  // Linearly interpolate rate p at cutoff (clamped to window endpoints like np.interp).
  double pStart = sampleAt(0).p;
  if (cutoff >= sampleAt(count_ - 1).t) {
    pStart = sampleAt(count_ - 1).p;
  } else if (cutoff > sampleAt(0).t) {
    for (size_t i = 0; i + 1 < count_; ++i) {
      const Sample& a = sampleAt(i);
      const Sample& b = sampleAt(i + 1);
      if (cutoff <= b.t) {
        const double frac = (cutoff - a.t) / (b.t - a.t);
        pStart = a.p + frac * (b.p - a.p);
        break;
      }
    }
  }

  const double residual = rate - pStart - dampingIntegral;
  const bool excited = std::fabs(integral) > config_.minIntegral;
  const double bEst = excited ? (residual / integral) : 0.0;
  const bool low = excited && std::fabs(bEst) < config_.minEffectiveness;
  const double residualFloor = config_.minResidual + noiseMargin +
                               config_.disturbanceBound * config_.windowS;
  const bool informative = excited && std::fabs(residual) > residualFloor && !low;
  const int candidate =
      informative ? ((residual * integral > 0.0) ? 1 : ((residual * integral < 0.0) ? -1 : 0))
                  : 0;

  bool switched = false;
  if (informative && !allowSwitch && candidate != sign_) {
    haveLastValid_ = true;
    lastValidS_ = timeS;
    pendingSign_ = 0;
  } else if (informative) {
    haveLastValid_ = true;
    lastValidS_ = timeS;
    if (candidate != pendingSign_) {
      pendingSign_ = candidate;
      pendingSinceS_ = timeS;
    }
    const bool persistent = (timeS - pendingSinceS_) >= (config_.persistenceS - 1e-10);
    const bool dwellOk = !haveLastSwitch_ || (timeS - lastSwitchS_) >= config_.dwellS;
    if (persistent && candidate == sign_) {
      confirmed_ = true;
    } else if (persistent && dwellOk) {
      sign_ = candidate;
      haveLastSwitch_ = true;
      lastSwitchS_ = timeS;
      confirmed_ = true;
      switched = true;
      resetEvidence();
      pushSample(cur);
    }
  } else {
    pendingSign_ = 0;
  }

  const bool staleNow = !haveLastValid_ || (timeS - lastValidS_) > config_.staleAfterS;
  SignEstimate out;
  out.sign = sign_;
  out.candidate = candidate;
  out.informative = informative;
  out.confirmed = confirmed_;
  out.stale = staleNow;
  out.switched = switched;
  out.residual = residual;
  out.integral = integral;
  out.effectiveness = bEst;
  out.lowAuthority = low;
  lastEstimate_ = out;
  return out;
}
