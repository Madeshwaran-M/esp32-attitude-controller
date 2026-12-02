// SPDX-License-Identifier: MIT
#include "attitude_core/attitude_controller.hpp"

#include "attitude_core/math_util.hpp"

namespace attcore {

AttitudeControllerConfig::AttitudeControllerConfig() {
  // Tuned on the host sim plant (~1 kg, 250 mm). Normalised torque per rad/s.
  PidGains rp;
  rp.kp = 0.05f;
  rp.ki = 0.30f;
  rp.kd = 0.0008f;
  rp.i_limit = 0.15f;
  rp.out_limit = 0.5f;
  rp.d_lpf_hz = 40.0f;
  PidGains yaw;
  yaw.kp = 0.25f;
  yaw.ki = 0.20f;
  yaw.kd = 0.0f;
  yaw.i_limit = 0.15f;
  yaw.out_limit = 0.3f;
  yaw.d_lpf_hz = 0.0f;
  rate = {rp, rp, yaw};
}

AttitudeController::AttitudeController(const AttitudeControllerConfig& cfg) { configure(cfg); }

void AttitudeController::configure(const AttitudeControllerConfig& cfg) {
  cfg_ = cfg;
  for (size_t i = 0; i < 3; ++i) pid_[i].set_gains(cfg.rate[i]);
}

Vec3 AttitudeController::angle_step(const Quat& q, const Quat& q_sp, const Vec3& rate_ff) {
  // q^-1 * q_sp puts the error in the current body frame.
  const Quat q_err = (q.conjugate() * q_sp).canonical();
  att_err_ = q_err.to_rotation_vector();
  Vec3 sp = att_err_.cwise(cfg_.angle_p) + rate_ff;
  sp.x = clamp(sp.x, -cfg_.max_rate.x, cfg_.max_rate.x);
  sp.y = clamp(sp.y, -cfg_.max_rate.y, cfg_.max_rate.y);
  sp.z = clamp(sp.z, -cfg_.max_rate.z, cfg_.max_rate.z);
  rate_sp_ = sp;
  return sp;
}

Vec3 AttitudeController::rate_step(const Vec3& rate_sp, const Vec3& gyro, float dt,
                                   const MixerSaturation& sat) {
  rate_sp_ = rate_sp;
  Vec3 torque;
  for (int i = 0; i < 3; ++i) {
    const size_t a = static_cast<size_t>(i);
    torque[i] = pid_[a].update(rate_sp[i], gyro[i], dt, sat.hi[a], sat.lo[a]);
  }
  return torque;
}

Vec3 AttitudeController::update(const Quat& q, const Quat& q_sp, const Vec3& rate_ff,
                                const Vec3& gyro, float dt, const MixerSaturation& sat) {
  return rate_step(angle_step(q, q_sp, rate_ff), gyro, dt, sat);
}

void AttitudeController::reset() {
  for (Pid& p : pid_) p.reset();
  rate_sp_ = {};
  att_err_ = {};
}

void AttitudeController::reset_integrators() {
  // D history is kept on purpose.
  for (Pid& p : pid_) p.reset_integrator();
}

}  // namespace attcore
