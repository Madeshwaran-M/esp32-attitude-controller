// SPDX-License-Identifier: MIT
// Attitude quaternion. Conventions for the whole project:
//   Hamilton, scalar first: q = [w, x, y, z]
//   q takes body vectors to earth: v_e = q * v_b * q^-1
//   earth NED, body FRD, Euler angles ZYX (yaw, pitch, roll)
#pragma once

#include "attitude_core/vec3.hpp"

namespace attcore {

struct Quat {
  float w{1.0f};
  float x{0.0f};
  float y{0.0f};
  float z{0.0f};

  constexpr Quat() = default;
  constexpr Quat(float w_, float x_, float y_, float z_) : w(w_), x(x_), y(y_), z(z_) {}

  static constexpr Quat identity() { return {}; }
  static Quat from_axis_angle(const Vec3& axis, float angle_rad);
  /// exp map
  static Quat from_rotation_vector(const Vec3& rv);
  static Quat from_euler(float roll, float pitch, float yaw);

  constexpr Quat operator*(const Quat& q) const {
    return {w * q.w - x * q.x - y * q.y - z * q.z,
            w * q.x + x * q.w + y * q.z - z * q.y,
            w * q.y - x * q.z + y * q.w + z * q.x,
            w * q.z + x * q.y - y * q.x + z * q.w};
  }

  constexpr Quat conjugate() const { return {w, -x, -y, -z}; }
  constexpr Vec3 vec() const { return {x, y, z}; }
  float norm() const;
  Quat normalized() const;
  /// Same rotation with w >= 0, i.e. the short way round.
  constexpr Quat canonical() const { return w < 0.0f ? Quat{-w, -x, -y, -z} : *this; }

  Vec3 rotate(const Vec3& v) const;          // body -> earth
  Vec3 rotate_inverse(const Vec3& v) const;  // earth -> body

  /// log map, |rv| <= pi
  Vec3 to_rotation_vector() const;
  Vec3 to_euler() const;
  /// body -> earth, row-major
  void to_dcm(float r[3][3]) const;

  /// Angle between body z and earth down, 0..pi.
  float tilt_angle() const;
  float angle_to(const Quat& o) const;
};

}  // namespace attcore
