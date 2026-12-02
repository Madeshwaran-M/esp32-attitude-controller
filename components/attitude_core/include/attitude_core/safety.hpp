// SPDX-License-Identifier: MIT
// Arming state machine and failsafes. Time is passed in so all of this can be
// tested on the host.
//
//            arm switch rising edge
//            + all preconditions ok
//   DISARMED ----------------------> ARMED
//      ^  ^                            |  \  kill / IMU timeout / tilt limit
//      |  |   arm switch low           |   \  / link-loss ramp finished
//      |  +----------------------------+    v
//      +------ arm switch low ------- FAILSAFE (latched, motors off)
//
// Link loss is the one soft failsafe: level the vehicle, ramp throttle down
// over link_loss_ramp_s, then cut.
#pragma once

#include <cstdint>

namespace attcore {

enum class ArmState : uint8_t { kDisarmed = 0, kArmed = 1, kFailsafe = 2 };

enum FailsafeFlag : uint8_t {
  kFsNone = 0,
  kFsImuTimeout = 1u << 0,
  kFsTiltLimit = 1u << 1,
  kFsKillSwitch = 1u << 2,
  kFsLinkLoss = 1u << 3,
};

enum ArmReject : uint8_t {
  kRejNone = 0,
  kRejKillSwitch = 1u << 0,
  kRejThrottle = 1u << 1,
  kRejTilt = 1u << 2,
  kRejImu = 1u << 3,
  kRejNotReady = 1u << 4,  // gyro cal still running
  kRejNoLink = 1u << 5,
};

struct SafetyConfig {
  uint32_t imu_timeout_us{20000};
  float tilt_limit_rad{1.0472f};      // 60 deg, treat as crashed/flipped
  float arm_max_tilt_rad{0.4363f};    // 25 deg
  float arm_max_throttle{0.05f};
  uint32_t link_timeout_us{500000};
  float link_loss_ramp_s{2.0f};
};

struct SafetyInputs {
  uint64_t now_us{0};
  bool imu_ok{false};
  bool ready{false};  // gyro cal done, estimator initialised
  float tilt_rad{0.0f};
  bool kill_switch{false};  // true = kill
  bool link_ok{false};
  bool arm_switch{false};
  float throttle{0.0f};
};

class Safety {
 public:
  explicit Safety(const SafetyConfig& cfg = {}) : cfg_(cfg) {}

  void configure(const SafetyConfig& cfg) { cfg_ = cfg; }
  const SafetyConfig& config() const { return cfg_; }

  ArmState update(const SafetyInputs& in);

  ArmState state() const { return state_; }
  bool armed() const { return state_ == ArmState::kArmed; }
  uint8_t failsafe_flags() const { return fs_flags_; }
  uint8_t arm_reject() const { return reject_; }
  /// 1 normally, ramps to 0 during a link-loss landing.
  float throttle_scale() const { return throttle_scale_; }
  bool link_loss_active() const { return link_loss_; }

 private:
  uint8_t arm_preconditions(const SafetyInputs& in) const;
  void enter_failsafe(uint8_t flag);

  SafetyConfig cfg_;
  ArmState state_{ArmState::kDisarmed};
  uint8_t fs_flags_{kFsNone};
  uint8_t reject_{kRejNone};
  bool prev_arm_switch_{true};  // so a switch left on at boot doesn't arm
  bool link_loss_{false};
  uint64_t link_loss_start_us_{0};
  float throttle_scale_{1.0f};
};

}  // namespace attcore
