// SPDX-License-Identifier: MIT
#include "attitude_core/pid.hpp"

#include "attitude_core/math_util.hpp"

namespace attcore {

void Pid::set_gains(const PidGains& g) {
  g_ = g;
  d_lpf_.set_cutoff(g.d_lpf_hz);
}

void Pid::reset() {
  integ_ = 0.0f;
  p_ = d_ = out_ = 0.0f;
  have_prev_ = false;
  d_lpf_.reset(0.0f);
}

float Pid::update(float setpoint, float measurement, float dt, bool sat_hi, bool sat_lo) {
  if (dt <= 0.0f) return out_;

  const float err = setpoint - measurement;
  p_ = g_.kp * err;

  float d_meas = 0.0f;
  if (have_prev_) d_meas = (measurement - prev_meas_) / dt;
  prev_meas_ = measurement;
  have_prev_ = true;
  d_ = -g_.kd * d_lpf_.apply(d_meas, dt);

  if (g_.ki > 0.0f) {
    bool freeze = false;
    if (g_.anti_windup) {
      const float unsat = p_ + integ_ + d_;
      const bool push_hi = err > 0.0f;
      const bool push_lo = err < 0.0f;
      freeze = (push_hi && (unsat >= g_.out_limit || sat_hi)) ||
               (push_lo && (unsat <= -g_.out_limit || sat_lo));
    }
    if (!freeze) integ_ += g_.ki * err * dt;
    if (g_.anti_windup) integ_ = clamp(integ_, -g_.i_limit, g_.i_limit);
  }

  out_ = clamp(p_ + integ_ + d_, -g_.out_limit, g_.out_limit);
  return out_;
}

}  // namespace attcore
