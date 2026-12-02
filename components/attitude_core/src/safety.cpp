// SPDX-License-Identifier: MIT
#include "attitude_core/safety.hpp"

#include "attitude_core/math_util.hpp"

namespace attcore {

uint8_t Safety::arm_preconditions(const SafetyInputs& in) const {
  uint8_t r = kRejNone;
  if (in.kill_switch) r |= kRejKillSwitch;
  if (in.throttle > cfg_.arm_max_throttle) r |= kRejThrottle;
  if (in.tilt_rad > cfg_.arm_max_tilt_rad) r |= kRejTilt;
  if (!in.imu_ok) r |= kRejImu;
  if (!in.ready) r |= kRejNotReady;
  if (!in.link_ok) r |= kRejNoLink;
  return r;
}

void Safety::enter_failsafe(uint8_t flag) {
  state_ = ArmState::kFailsafe;
  fs_flags_ = static_cast<uint8_t>(fs_flags_ | flag);
  throttle_scale_ = 0.0f;
}

ArmState Safety::update(const SafetyInputs& in) {
  const bool arm_edge = in.arm_switch && !prev_arm_switch_;
  prev_arm_switch_ = in.arm_switch;
  reject_ = arm_preconditions(in);

  switch (state_) {
    case ArmState::kDisarmed:
      fs_flags_ = kFsNone;
      throttle_scale_ = 1.0f;
      link_loss_ = false;
      if (arm_edge && reject_ == kRejNone) state_ = ArmState::kArmed;
      break;

    case ArmState::kArmed: {
      if (in.kill_switch) {
        enter_failsafe(kFsKillSwitch);
        break;
      }
      if (!in.imu_ok) {
        enter_failsafe(kFsImuTimeout);
        break;
      }
      if (in.tilt_rad > cfg_.tilt_limit_rad) {
        enter_failsafe(kFsTiltLimit);
        break;
      }
      // Link loss latches: a link that comes back mid-ramp doesn't cancel it.
      if (!in.link_ok && !link_loss_) {
        link_loss_ = true;
        link_loss_start_us_ = in.now_us;
        fs_flags_ = static_cast<uint8_t>(fs_flags_ | kFsLinkLoss);
      }
      if (link_loss_) {
        const float t = static_cast<float>(in.now_us - link_loss_start_us_) * 1e-6f;
        throttle_scale_ =
            cfg_.link_loss_ramp_s > 0.0f ? clamp(1.0f - t / cfg_.link_loss_ramp_s, 0.0f, 1.0f)
                                         : 0.0f;
        if (throttle_scale_ <= 0.0f) {
          enter_failsafe(kFsLinkLoss);
          break;
        }
        break;  // ignore the (stale) arm switch while landing
      }
      if (!in.arm_switch) state_ = ArmState::kDisarmed;
      break;
    }

    case ArmState::kFailsafe:
      throttle_scale_ = 0.0f;
      // Pilot has to disarm (and release kill) to get out.
      if (!in.arm_switch && !in.kill_switch) {
        state_ = ArmState::kDisarmed;
        link_loss_ = false;
      }
      break;
  }
  return state_;
}

}  // namespace attcore
