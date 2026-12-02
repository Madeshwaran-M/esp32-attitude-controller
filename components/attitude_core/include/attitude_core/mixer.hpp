// SPDX-License-Identifier: MIT
// Quad X mixer. Motor numbering is the PX4 "Quadrotor X" one (top view):
//
//                nose (+x)
//                   ^
//          M3 (CW)  |  M1 (CCW)      nose = +x (forward), between M3 and M1
//               \   |   /            +y = right
//               [FC] ---> +y         +z = down
//               /       \  .
//          M2 (CCW)      M4 (CW)
//
// Thrust is 0..1 and torques are in motor units: a roll command of r moves
// each motor by +/- r.
//
// When things don't fit, roll/pitch win over thrust and thrust wins over yaw:
//   1. roll/pitch differential wider than [0, 1] is scaled down as a whole,
//      so the direction of the correction is kept
//   2. collective is shifted until every motor fits (air-mode, so there is
//      still authority at zero and full throttle)
//   3. yaw gets what headroom is left
// The clipped directions are reported back so the rate PIDs stop integrating.
#pragma once

#include <array>
#include <cstdint>

#include "attitude_core/vec3.hpp"

namespace attcore {

constexpr int kNumMotors = 4;

struct MixerSaturation {
  // [roll, pitch, yaw]: command clipped in the + / - direction
  std::array<bool, 3> hi{};
  std::array<bool, 3> lo{};
  bool thrust_adjusted{false};

  bool any() const {
    return hi[0] || hi[1] || hi[2] || lo[0] || lo[1] || lo[2] || thrust_adjusted;
  }
  /// b0..2 hi(r,p,y), b3..5 lo(r,p,y), b6 thrust
  uint8_t bits() const;
};

struct MixerOutput {
  std::array<float, kNumMotors> motor{};
  MixerSaturation sat{};
};

class QuadXMixer {
 public:
  static constexpr std::array<float, kNumMotors> kRoll{-1.0f, 1.0f, 1.0f, -1.0f};
  static constexpr std::array<float, kNumMotors> kPitch{1.0f, -1.0f, 1.0f, -1.0f};
  static constexpr std::array<float, kNumMotors> kYaw{1.0f, 1.0f, -1.0f, -1.0f};

  MixerOutput mix(float thrust, const Vec3& torque) const;
};

}  // namespace attcore
