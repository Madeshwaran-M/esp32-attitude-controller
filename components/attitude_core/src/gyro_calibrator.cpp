// SPDX-License-Identifier: MIT
#include "attitude_core/gyro_calibrator.hpp"

#include <algorithm>

namespace attcore {

void GyroCalibrator::restart() {
  n_ = 0;
  done_ = false;
  sum_g_ = sum_a_ = {};
}

float GyroCalibrator::progress() const {
  if (done_ || n_target_ == 0) return 1.0f;
  return static_cast<float>(n_) / static_cast<float>(n_target_);
}

bool GyroCalibrator::add(const Vec3& gyro, const Vec3& accel) {
  if (done_) return true;
  if (n_target_ == 0) {
    accel_mean_ = accel;
    done_ = true;
    return true;
  }
  if (n_ == 0) {
    min_g_ = max_g_ = gyro;
  } else {
    for (int i = 0; i < 3; ++i) {
      min_g_[i] = std::min(min_g_[i], gyro[i]);
      max_g_[i] = std::max(max_g_[i], gyro[i]);
    }
  }
  for (int i = 0; i < 3; ++i) {
    if (max_g_[i] - min_g_[i] > threshold_) {  // moved, start over
      ++restarts_;
      restart();
      return false;
    }
  }
  sum_g_ += gyro;
  sum_a_ += accel;
  if (++n_ >= n_target_) {
    const float inv = 1.0f / static_cast<float>(n_);
    offset_ = sum_g_ * inv;
    accel_mean_ = sum_a_ * inv;
    done_ = true;
  }
  return done_;
}

}  // namespace attcore
