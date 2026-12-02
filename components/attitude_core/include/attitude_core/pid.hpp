// SPDX-License-Identifier: MIT
// Rate-loop PID. D is taken on the measurement so setpoint steps don't kick,
// and goes through a PT1. Anti-windup is conditional integration: the
// integrator stops while either the PID output or the mixer is saturated in
// the direction the error is pushing. The integrator is also hard-clamped.
#pragma once

#include "attitude_core/filters.hpp"

namespace attcore {

struct PidGains {
  float kp{0.0f};
  float ki{0.0f};
  float kd{0.0f};
  float i_limit{0.3f};
  float out_limit{1.0f};
  float d_lpf_hz{40.0f};  // <= 0: unfiltered D
  bool anti_windup{true};
};

class Pid {
 public:
  Pid() = default;
  explicit Pid(const PidGains& g) { set_gains(g); }

  void set_gains(const PidGains& g);
  const PidGains& gains() const { return g_; }

  /// sat_hi / sat_lo: the actuator downstream is saturated in +/-.
  float update(float setpoint, float measurement, float dt, bool sat_hi = false,
               bool sat_lo = false);

  void reset();
  void reset_integrator() { integ_ = 0.0f; }
  float integrator() const { return integ_; }
  float p_term() const { return p_; }
  float d_term() const { return d_; }

 private:
  PidGains g_{};
  Pt1Filter d_lpf_{};
  float integ_{0.0f};
  float prev_meas_{0.0f};
  float p_{0.0f};
  float d_{0.0f};
  float out_{0.0f};
  bool have_prev_{false};
};

}  // namespace attcore
