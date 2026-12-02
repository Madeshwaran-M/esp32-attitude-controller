// SPDX-License-Identifier: MIT
#include "attitude_core/estimator.hpp"

#include <cmath>

#include "attitude_core/math_util.hpp"

namespace attcore {

namespace {

bool accel_plausible(const Vec3& accel, float reject) {
  const float n = accel.norm();
  if (n < 1e-3f) return false;
  return std::fabs(n / kGravity - 1.0f) <= reject;
}

}  // namespace

Quat attitude_from_accel(const Vec3& a) {
  // a = R^T (0,0,-g) = (g sin(pitch), -g sin(roll)cos(pitch), -g cos(roll)cos(pitch))
  const float roll = std::atan2(-a.y, -a.z);
  const float pitch = std::atan2(a.x, std::sqrt(a.y * a.y + a.z * a.z));
  return Quat::from_euler(roll, pitch, 0.0f);
}

void MahonyFilter::reset(const Quat& q) {
  q_ = q.normalized();
  i_term_ = {};
  err_ = {};
  accel_used_ = false;
}

void MahonyFilter::update(const Vec3& gyro, const Vec3& accel, float dt) {
  if (dt <= 0.0f) return;

  Vec3 omega = gyro;
  accel_used_ = accel_plausible(accel, p_.accel_reject);
  if (accel_used_) {
    // Predicted specific-force direction, R^T (0,0,-1).
    const Vec3 v_hat = -q_.rotate_inverse(Vec3{0.0f, 0.0f, 1.0f});
    const Vec3 a_n = accel.normalized();
    err_ = a_n.cross(v_hat);

    if (p_.ki > 0.0f && err_.norm() < p_.i_gate) {
      i_term_ += err_ * (p_.ki * dt);
      i_term_.x = clamp(i_term_.x, -p_.bias_limit, p_.bias_limit);
      i_term_.y = clamp(i_term_.y, -p_.bias_limit, p_.bias_limit);
      i_term_.z = clamp(i_term_.z, -p_.bias_limit, p_.bias_limit);
    }
    omega += err_ * p_.kp;
  } else {
    err_ = {};
  }
  omega += i_term_;

  // exact for constant omega over the step
  q_ = (q_ * Quat::from_rotation_vector(omega * dt)).normalized();
}

void ComplementaryFilter::reset(const Quat& q) {
  const Vec3 e = q.normalized().to_euler();
  roll_ = e.x;
  pitch_ = e.y;
  yaw_ = e.z;
  accel_used_ = false;
}

void ComplementaryFilter::update(const Vec3& g, const Vec3& accel, float dt) {
  if (dt <= 0.0f) return;

  // body rates -> ZYX Euler rates
  const float sr = std::sin(roll_), cr = std::cos(roll_);
  float cp = std::cos(pitch_);
  if (std::fabs(cp) < 1e-3f) cp = std::copysign(1e-3f, cp);
  const float tp = std::sin(pitch_) / cp;

  roll_ += (g.x + sr * tp * g.y + cr * tp * g.z) * dt;
  pitch_ += (cr * g.y - sr * g.z) * dt;
  yaw_ += ((sr * g.y + cr * g.z) / cp) * dt;

  accel_used_ = accel_plausible(accel, p_.accel_reject);
  if (accel_used_) {
    const float roll_acc = std::atan2(-accel.y, -accel.z);
    const float pitch_acc =
        std::atan2(accel.x, std::sqrt(accel.y * accel.y + accel.z * accel.z));
    const float k = dt / (p_.tau + dt);  // 1 - alpha
    roll_ += k * wrap_pi(roll_acc - roll_);
    pitch_ += k * wrap_pi(pitch_acc - pitch_);
  }
  roll_ = wrap_pi(roll_);
  pitch_ = clamp(pitch_, -0.5f * kPi, 0.5f * kPi);
  yaw_ = wrap_pi(yaw_);
}

Quat ComplementaryFilter::attitude() const { return Quat::from_euler(roll_, pitch_, yaw_); }

}  // namespace attcore
