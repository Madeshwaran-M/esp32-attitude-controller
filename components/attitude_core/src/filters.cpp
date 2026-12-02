// SPDX-License-Identifier: MIT
#include "attitude_core/filters.hpp"

#include <cmath>

#include "attitude_core/math_util.hpp"

namespace attcore {

void Pt1Filter::set_cutoff(float cutoff_hz) {
  rc_ = cutoff_hz > 0.0f ? 1.0f / (kTwoPi * cutoff_hz) : 0.0f;
}

float Pt1Filter::apply(float x, float dt) {
  if (rc_ <= 0.0f || dt <= 0.0f) {
    y_ = x;
    return y_;
  }
  const float alpha = dt / (rc_ + dt);
  y_ += alpha * (x - y_);
  return y_;
}

void BiquadLowPass::configure(float cutoff_hz, float sample_hz) {
  enabled_ = cutoff_hz > 0.0f && sample_hz > 0.0f && cutoff_hz < 0.5f * sample_hz;
  if (!enabled_) return;
  const float w0 = kTwoPi * cutoff_hz / sample_hz;
  const float cw = std::cos(w0);
  const float alpha = std::sin(w0) / (2.0f * 0.70710678f);  // Q = 1/sqrt(2)
  const float a0 = 1.0f + alpha;
  b0_ = 0.5f * (1.0f - cw) / a0;
  b1_ = (1.0f - cw) / a0;
  b2_ = b0_;
  a1_ = -2.0f * cw / a0;
  a2_ = (1.0f - alpha) / a0;
  reset(0.0f);
}

float BiquadLowPass::apply(float x) {
  if (!enabled_) return x;
  const float y = b0_ * x + s1_;
  s1_ = b1_ * x - a1_ * y + s2_;
  s2_ = b2_ * x - a2_ * y;
  return y;
}

void BiquadLowPass::reset(float x) {
  // DC gain is 1, so the steady-state output is x.
  s1_ = x - b0_ * x;
  s2_ = b2_ * x - a2_ * x;
}

}  // namespace attcore
