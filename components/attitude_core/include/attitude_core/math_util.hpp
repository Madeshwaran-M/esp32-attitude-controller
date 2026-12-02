// SPDX-License-Identifier: MIT
// float only: the ESP32 FPU is single precision, double is done in software.
#pragma once

#include <cmath>

namespace attcore {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kTwoPi = 2.0f * kPi;
constexpr float kGravity = 9.80665f;

constexpr float deg2rad(float deg) { return deg * (kPi / 180.0f); }
constexpr float rad2deg(float rad) { return rad * (180.0f / kPi); }

template <typename T>
constexpr T clamp(T v, T lo, T hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

// to (-pi, pi]
inline float wrap_pi(float a) {
  a = std::fmod(a + kPi, kTwoPi);
  if (a < 0.0f) a += kTwoPi;
  return a - kPi;
}

inline float sq(float v) { return v * v; }

}  // namespace attcore
