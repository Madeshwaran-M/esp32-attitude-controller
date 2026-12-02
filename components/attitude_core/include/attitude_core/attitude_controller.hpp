// SPDX-License-Identifier: MIT
// Cascaded attitude controller.
//
//   outer: q_err = q^-1 * q_sp,  rate_sp = Kp .* log(q_err) + rate_ff
//   inner: per-axis rate PID -> normalised torque for the mixer
//
// The outer error is taken on SO(3) rather than in Euler angles, so there is
// no gimbal-lock case and yaw always goes the short way round.
#pragma once

#include <array>

#include "attitude_core/mixer.hpp"
#include "attitude_core/pid.hpp"
#include "attitude_core/quat.hpp"
#include "attitude_core/vec3.hpp"

namespace attcore {

struct AttitudeControllerConfig {
  Vec3 angle_p{8.0f, 8.0f, 4.0f};  ///< outer P [1/s]
  Vec3 max_rate{3.84f, 3.84f, 2.6f};  ///< rate setpoint clamp [rad/s] (220/220/150 dps)
  std::array<PidGains, 3> rate{};  ///< roll, pitch, yaw rate PIDs

  AttitudeControllerConfig();
};

class AttitudeController {
 public:
  explicit AttitudeController(const AttitudeControllerConfig& cfg = {});

  void configure(const AttitudeControllerConfig& cfg);
  const AttitudeControllerConfig& config() const { return cfg_; }

  /// Attitude error -> body rate setpoint [rad/s].
  Vec3 angle_step(const Quat& q, const Quat& q_sp, const Vec3& rate_ff = {});

  /// `sat` is the mixer saturation from the previous cycle, so anti-windup
  /// lags by one sample.
  Vec3 rate_step(const Vec3& rate_sp, const Vec3& gyro, float dt,
                 const MixerSaturation& sat = {});

  Vec3 update(const Quat& q, const Quat& q_sp, const Vec3& rate_ff, const Vec3& gyro,
              float dt, const MixerSaturation& sat = {});

  void reset();
  void reset_integrators();

  const Vec3& rate_setpoint() const { return rate_sp_; }
  const Vec3& attitude_error() const { return att_err_; }
  const Pid& pid(int axis) const { return pid_[static_cast<size_t>(axis)]; }

 private:
  AttitudeControllerConfig cfg_;
  std::array<Pid, 3> pid_{};
  Vec3 rate_sp_{};
  Vec3 att_err_{};
};

}  // namespace attcore
