// SPDX-License-Identifier: MIT
#pragma once

namespace attcore {

/// PT1 low-pass. Alpha comes from the measured dt each call, so loop jitter
/// doesn't move the cutoff.
class Pt1Filter {
 public:
  Pt1Filter() = default;
  explicit Pt1Filter(float cutoff_hz) { set_cutoff(cutoff_hz); }

  void set_cutoff(float cutoff_hz);
  // cutoff <= 0 means pass-through
  float apply(float x, float dt);
  void reset(float x = 0.0f) { y_ = x; }
  float value() const { return y_; }

 private:
  float rc_{0.0f};  // 1 / (2 pi fc); 0 = pass-through
  float y_{0.0f};
};

/// 2nd-order Butterworth (RBJ cookbook), DF-II transposed, fixed sample rate.
class BiquadLowPass {
 public:
  BiquadLowPass() = default;
  BiquadLowPass(float cutoff_hz, float sample_hz) { configure(cutoff_hz, sample_hz); }

  /// cutoff <= 0 or >= Nyquist gives a pass-through.
  void configure(float cutoff_hz, float sample_hz);
  float apply(float x);
  /// Steady state for a constant input x.
  void reset(float x = 0.0f);
  bool enabled() const { return enabled_; }

 private:
  bool enabled_{false};
  float b0_{1.0f}, b1_{0.0f}, b2_{0.0f}, a1_{0.0f}, a2_{0.0f};
  float s1_{0.0f}, s2_{0.0f};
};

}  // namespace attcore
