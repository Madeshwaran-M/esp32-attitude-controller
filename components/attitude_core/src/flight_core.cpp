// SPDX-License-Identifier: MIT
#include "attitude_core/flight_core.hpp"

#include "attitude_core/math_util.hpp"

namespace attcore {

FlightCore::FlightCore(const FlightCoreConfig& cfg) { configure(cfg); }

void FlightCore::configure(const FlightCoreConfig& cfg) {
  cfg_ = cfg;
  mahony_.set_params(cfg.mahony);
  comp_.set_params(cfg.complementary);
  est_ = cfg.estimator == EstimatorType::kComplementary
             ? static_cast<AttitudeEstimator*>(&comp_)
             : static_cast<AttitudeEstimator*>(&mahony_);
  cal_ = GyroCalibrator(cfg.gyro_cal_samples);
  for (BiquadLowPass& f : gyro_lpf_) f.configure(cfg.gyro_lpf_hz, cfg.loop_hz);
  ctrl_.configure(cfg.control);
  safety_.configure(cfg.safety);
  have_imu_ = ready_ = false;
  out_ = {};
}

void FlightCore::reset_control() {
  ctrl_.reset();
  yaw_sp_ = est_->attitude().to_euler().z;
  out_.sat = {};
}

CoreOutput FlightCore::step(const ImuSample* imu, const PilotCommand& cmd, bool kill_switch,
                            uint64_t now_us) {
  const float nominal_dt = 1.0f / cfg_.loop_hz;
  out_.ran_control = false;

  if (imu != nullptr) {
    float dt = nominal_dt;
    if (have_imu_ && imu->t_us > last_imu_us_) {
      dt = clamp(static_cast<float>(imu->t_us - last_imu_us_) * 1e-6f, 0.2f * nominal_dt,
                 10.0f * nominal_dt);
    }
    have_imu_ = true;
    last_imu_us_ = imu->t_us;
    out_.dt = dt;

    if (!ready_) {
      if (cal_.add(imu->gyro, imu->accel)) {
        // Start from the averaged accel so there's no convergence transient.
        est_->reset(attitude_from_accel(cal_.mean_accel()));
        for (BiquadLowPass& f : gyro_lpf_) f.reset(0.0f);
        ready_ = true;
        reset_control();
      }
    } else {
      Vec3 g = imu->gyro - cal_.gyro_offset();
      for (int i = 0; i < 3; ++i) g[i] = gyro_lpf_[static_cast<size_t>(i)].apply(g[i]);
      gyro_f_ = g;
      est_->update(g, imu->accel, dt);
    }
  }

  const Quat q = est_->attitude();
  out_.q = q;
  out_.gyro = gyro_f_;

  SafetyInputs si;
  si.now_us = now_us;
  const uint64_t imu_age = now_us > last_imu_us_ ? now_us - last_imu_us_ : 0;
  si.imu_ok = have_imu_ && imu_age <= cfg_.safety.imu_timeout_us;
  si.ready = ready_;
  si.tilt_rad = q.tilt_angle();
  si.kill_switch = kill_switch;
  si.link_ok = cmd.t_us != 0 && now_us >= cmd.t_us &&
               (now_us - cmd.t_us) <= cfg_.safety.link_timeout_us;
  si.arm_switch = cmd.arm;
  si.throttle = cmd.throttle;
  const ArmState prev_state = safety_.state();
  const ArmState state = safety_.update(si);
  out_.state = state;
  out_.failsafe = safety_.failsafe_flags();
  out_.arm_reject = safety_.arm_reject();

  if (state != ArmState::kArmed) {
    out_.motor.fill(0.0f);
    out_.rate_sp = out_.torque = {};
    reset_control();
    out_.q_sp = Quat::from_euler(0.0f, 0.0f, yaw_sp_);
    return out_;
  }
  if (prev_state != ArmState::kArmed) reset_control();

  // No new sample: hold the last outputs.
  if (imu == nullptr || !ready_) return out_;

  const bool link_loss = safety_.link_loss_active();
  float roll_sp = link_loss ? 0.0f : clamp(cmd.roll, -cfg_.max_tilt_cmd_rad, cfg_.max_tilt_cmd_rad);
  float pitch_sp =
      link_loss ? 0.0f : clamp(cmd.pitch, -cfg_.max_tilt_cmd_rad, cfg_.max_tilt_cmd_rad);
  const float yaw_rate = link_loss ? 0.0f : cmd.yaw_rate;
  const float throttle = clamp(cmd.throttle, 0.0f, 1.0f) * safety_.throttle_scale();

  const float dt = out_.dt;
  const bool on_ground = throttle < cfg_.ground_throttle;
  if (on_ground) {
    ctrl_.reset_integrators();
    yaw_sp_ = q.to_euler().z;
    roll_sp = pitch_sp = 0.0f;
  } else {
    yaw_sp_ = wrap_pi(yaw_sp_ + yaw_rate * dt);
  }
  const Quat q_sp = Quat::from_euler(roll_sp, pitch_sp, yaw_sp_);
  out_.q_sp = q_sp;

  const Vec3 ff{0.0f, 0.0f, on_ground ? 0.0f : yaw_rate};
  Vec3 torque = ctrl_.update(q, q_sp, ff, gyro_f_, dt, out_.sat);
  // Air-mode on the ground would spin motors up fighting the ground contact.
  if (on_ground) torque = {};
  const MixerOutput mix = mixer_.mix(throttle, torque);

  out_.rate_sp = ctrl_.rate_setpoint();
  out_.torque = torque;
  out_.sat = mix.sat;
  const float idle = clamp(cfg_.motor_idle, 0.0f, 0.5f);
  for (size_t i = 0; i < kNumMotors; ++i) out_.motor[i] = idle + (1.0f - idle) * mix.motor[i];
  out_.ran_control = true;
  return out_;
}

}  // namespace attcore
