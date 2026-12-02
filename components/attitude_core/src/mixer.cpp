// SPDX-License-Identifier: MIT
#include "attitude_core/mixer.hpp"

#include <algorithm>

#include "attitude_core/math_util.hpp"

namespace attcore {

uint8_t MixerSaturation::bits() const {
  uint8_t b = 0;
  for (int i = 0; i < 3; ++i) {
    if (hi[i]) b = static_cast<uint8_t>(b | (1u << i));
    if (lo[i]) b = static_cast<uint8_t>(b | (1u << (3 + i)));
  }
  if (thrust_adjusted) b = static_cast<uint8_t>(b | (1u << 6));
  return b;
}

MixerOutput QuadXMixer::mix(float thrust, const Vec3& torque) const {
  MixerOutput out;
  float roll = torque.x;
  float pitch = torque.y;
  float yaw = torque.z;
  thrust = clamp(thrust, 0.0f, 1.0f);

  std::array<float, kNumMotors> rp{};
  for (int i = 0; i < kNumMotors; ++i) rp[i] = roll * kRoll[i] + pitch * kPitch[i];
  float rp_min = *std::min_element(rp.begin(), rp.end());
  float rp_max = *std::max_element(rp.begin(), rp.end());
  const float span = rp_max - rp_min;
  if (span > 1.0f) {
    const float s = 1.0f / span;
    for (float& v : rp) v *= s;
    rp_min *= s;
    rp_max *= s;
    roll *= s;
    pitch *= s;
    out.sat.hi[0] = torque.x > 0.0f;
    out.sat.lo[0] = torque.x < 0.0f;
    out.sat.hi[1] = torque.y > 0.0f;
    out.sat.lo[1] = torque.y < 0.0f;
  }

  // span <= 1 here, so a collective that fits always exists.
  float t = thrust;
  if (t + rp_max > 1.0f) t = 1.0f - rp_max;
  if (t + rp_min < 0.0f) t = -rp_min;
  out.sat.thrust_adjusted = std::fabs(t - thrust) > 1e-6f;

  float y_lo = -1e9f, y_hi = 1e9f;
  for (int i = 0; i < kNumMotors; ++i) {
    const float base = t + rp[i];  // in [0, 1]
    if (kYaw[i] > 0.0f) {
      y_hi = std::min(y_hi, 1.0f - base);
      y_lo = std::max(y_lo, -base);
    } else {
      y_hi = std::min(y_hi, base);
      y_lo = std::max(y_lo, base - 1.0f);
    }
  }
  if (yaw > y_hi) {
    yaw = y_hi;
    out.sat.hi[2] = true;
  } else if (yaw < y_lo) {
    yaw = y_lo;
    out.sat.lo[2] = true;
  }

  for (int i = 0; i < kNumMotors; ++i) {
    out.motor[i] = clamp(t + rp[i] + yaw * kYaw[i], 0.0f, 1.0f);
  }
  return out;
}

}  // namespace attcore
