// SPDX-License-Identifier: MIT
// Boot gyro offset: average N samples, start over if the peak-to-peak spread
// on any axis says the vehicle was moved.
#pragma once

#include <cstdint>

#include "attitude_core/vec3.hpp"

namespace attcore {

class GyroCalibrator {
 public:
  /// samples == 0 skips calibration.
  explicit GyroCalibrator(uint32_t samples = 1000, float motion_threshold = 0.08f)
      : n_target_(samples), threshold_(motion_threshold) {}

  /// Returns true once done.
  bool add(const Vec3& gyro, const Vec3& accel);
  void restart();

  bool done() const { return done_; }
  Vec3 gyro_offset() const { return offset_; }
  Vec3 mean_accel() const { return accel_mean_; }
  uint32_t restarts() const { return restarts_; }
  float progress() const;

 private:
  uint32_t n_target_;
  float threshold_;
  uint32_t n_{0};
  uint32_t restarts_{0};
  bool done_{false};
  Vec3 sum_g_{}, sum_a_{}, min_g_{}, max_g_{};
  Vec3 offset_{}, accel_mean_{};
};

}  // namespace attcore
