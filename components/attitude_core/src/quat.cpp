// SPDX-License-Identifier: MIT
#include "attitude_core/quat.hpp"

#include <cmath>

#include "attitude_core/math_util.hpp"

namespace attcore {

Quat Quat::from_axis_angle(const Vec3& axis, float angle_rad) {
  const Vec3 n = axis.normalized();
  const float h = 0.5f * angle_rad;
  const float s = std::sin(h);
  return {std::cos(h), n.x * s, n.y * s, n.z * s};
}

Quat Quat::from_rotation_vector(const Vec3& rv) {
  const float angle = rv.norm();
  if (angle < 1e-6f) {
    // small-angle form, avoids dividing by ~0
    const Vec3 h = rv * 0.5f;
    return Quat{1.0f - 0.5f * h.norm_sq(), h.x, h.y, h.z}.normalized();
  }
  return from_axis_angle(rv / angle, angle);
}

Quat Quat::from_euler(float roll, float pitch, float yaw) {
  const float cr = std::cos(0.5f * roll), sr = std::sin(0.5f * roll);
  const float cp = std::cos(0.5f * pitch), sp = std::sin(0.5f * pitch);
  const float cy = std::cos(0.5f * yaw), sy = std::sin(0.5f * yaw);
  return {cr * cp * cy + sr * sp * sy,
          sr * cp * cy - cr * sp * sy,
          cr * sp * cy + sr * cp * sy,
          cr * cp * sy - sr * sp * cy};
}

float Quat::norm() const { return std::sqrt(w * w + x * x + y * y + z * z); }

Quat Quat::normalized() const {
  const float n = norm();
  if (n < 1e-12f) return identity();
  const float inv = 1.0f / n;
  return {w * inv, x * inv, y * inv, z * inv};
}

Vec3 Quat::rotate(const Vec3& v) const {
  // v' = v + 2w(u x v) + 2u x (u x v); cheaper than building the DCM
  const Vec3 u{x, y, z};
  const Vec3 t = u.cross(v) * 2.0f;
  return v + t * w + u.cross(t);
}

Vec3 Quat::rotate_inverse(const Vec3& v) const { return conjugate().rotate(v); }

Vec3 Quat::to_rotation_vector() const {
  const Quat q = normalized().canonical();
  const Vec3 v = q.vec();
  const float vn = v.norm();
  if (vn < 1e-7f) return v * 2.0f;
  const float angle = 2.0f * std::atan2(vn, q.w);
  return v * (angle / vn);
}

Vec3 Quat::to_euler() const {
  const float roll = std::atan2(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
  const float sinp = clamp(2.0f * (w * y - z * x), -1.0f, 1.0f);
  const float pitch = std::asin(sinp);
  const float yaw = std::atan2(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
  return {roll, pitch, yaw};
}

void Quat::to_dcm(float r[3][3]) const {
  const float ww = w * w, xx = x * x, yy = y * y, zz = z * z;
  r[0][0] = ww + xx - yy - zz;
  r[0][1] = 2.0f * (x * y - w * z);
  r[0][2] = 2.0f * (x * z + w * y);
  r[1][0] = 2.0f * (x * y + w * z);
  r[1][1] = ww - xx + yy - zz;
  r[1][2] = 2.0f * (y * z - w * x);
  r[2][0] = 2.0f * (x * z - w * y);
  r[2][1] = 2.0f * (y * z + w * x);
  r[2][2] = ww - xx - yy + zz;
}

float Quat::tilt_angle() const {
  // R[2][2] = cos(tilt) = w^2 - x^2 - y^2 + z^2 for a unit quaternion.
  const Quat q = normalized();
  const float c = q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z;
  return std::acos(clamp(c, -1.0f, 1.0f));
}

float Quat::angle_to(const Quat& o) const {
  const Quat d = (conjugate() * o).normalized().canonical();
  return 2.0f * std::atan2(d.vec().norm(), d.w);
}

}  // namespace attcore
