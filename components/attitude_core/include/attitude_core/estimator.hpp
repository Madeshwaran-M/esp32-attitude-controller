// SPDX-License-Identifier: MIT
// Attitude estimators. Inputs are body FRD: gyro in rad/s, accel as specific
// force in m/s^2 (level and at rest it reads (0, 0, -g)).
#pragma once

#include "attitude_core/quat.hpp"
#include "attitude_core/vec3.hpp"

namespace attcore {

class AttitudeEstimator {
 public:
  virtual ~AttitudeEstimator() = default;
  virtual void reset(const Quat& q) = 0;
  virtual void update(const Vec3& gyro, const Vec3& accel, float dt) = 0;
  virtual Quat attitude() const = 0;
  /// Zero for filters that don't estimate bias.
  virtual Vec3 gyro_bias() const { return {}; }
  virtual bool accel_used() const = 0;
};

/// Roll/pitch from a static accel reading, yaw = 0.
Quat attitude_from_accel(const Vec3& accel);

struct MahonyParams {
  float kp{1.0f};               ///< proportional gain [rad/s per unit error]
  float ki{0.05f};              ///< integral gain (gyro bias estimation)
  float accel_reject{0.15f};    ///< skip correction if | |a|/g - 1 | > this
  float bias_limit{0.1f};       ///< |bias estimate| clamp per axis [rad/s]
  /// Only integrate bias while |innovation| (roughly sin(tilt error)) is
  /// below this, otherwise converging from a bad initial attitude winds the
  /// bias estimate up. 0.17 is about 10 deg.
  float i_gate{0.17f};
};

/// Explicit complementary filter with bias estimation from Mahony, Hamel &
/// Pflimlin, "Nonlinear Complementary Filters on the Special Orthogonal Group",
/// IEEE TAC 2008.
class MahonyFilter final : public AttitudeEstimator {
 public:
  explicit MahonyFilter(const MahonyParams& p = {}) : p_(p) {}

  void set_params(const MahonyParams& p) { p_ = p; }
  void reset(const Quat& q) override;
  void update(const Vec3& gyro, const Vec3& accel, float dt) override;
  Quat attitude() const override { return q_; }
  Vec3 gyro_bias() const override { return -i_term_; }
  bool accel_used() const override { return accel_used_; }
  /// Last innovation, a_meas x a_pred.
  Vec3 error() const { return err_; }

 private:
  MahonyParams p_;
  Quat q_{};
  Vec3 i_term_{};
  Vec3 err_{};
  bool accel_used_{false};
};

struct ComplementaryParams {
  float tau{0.5f};            ///< crossover time constant [s]
  float accel_reject{0.15f};
};

/// Textbook Euler-angle complementary filter, kept as a baseline:
///   angle = a*(angle + euler_rate*dt) + (1-a)*accel_angle,  a = tau/(tau+dt)
/// Yaw is pure gyro integration. Singular at +/-90 deg pitch and has no bias
/// estimate, which is why Mahony is the default.
class ComplementaryFilter final : public AttitudeEstimator {
 public:
  explicit ComplementaryFilter(const ComplementaryParams& p = {}) : p_(p) {}

  void set_params(const ComplementaryParams& p) { p_ = p; }
  void reset(const Quat& q) override;
  void update(const Vec3& gyro, const Vec3& accel, float dt) override;
  Quat attitude() const override;
  bool accel_used() const override { return accel_used_; }

 private:
  ComplementaryParams p_;
  float roll_{0.0f}, pitch_{0.0f}, yaw_{0.0f};
  bool accel_used_{false};
};

}  // namespace attcore
