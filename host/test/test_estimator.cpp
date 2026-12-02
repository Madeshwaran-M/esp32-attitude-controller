// SPDX-License-Identifier: MIT
#include <random>

#include "attitude_core/estimator.hpp"
#include "attitude_core/gyro_calibrator.hpp"
#include "attitude_core/math_util.hpp"
#include "harness.hpp"

using namespace attcore;

namespace {

// Ideal accelerometer for a vehicle at rest: a = R^T (0, 0, -g).
Vec3 accel_at_rest(const Quat& q) { return q.rotate_inverse({0.0f, 0.0f, -kGravity}); }

// Tilt-only error (yaw is unobservable from the accelerometer).
float tilt_error_deg(const Quat& est, const Quat& truth) {
  const Vec3 down_est = est.rotate_inverse({0, 0, 1});
  const Vec3 down_true = truth.rotate_inverse({0, 0, 1});
  return rad2deg(std::acos(clamp(down_est.dot(down_true), -1.0f, 1.0f)));
}

}  // namespace

TEST_CASE("estimator: accel-only attitude for known tilts") {
  for (float r : {-40.0f, 0.0f, 25.0f}) {
    for (float p : {-30.0f, 0.0f, 15.0f}) {
      const Quat truth = Quat::from_euler(deg2rad(r), deg2rad(p), 0);
      const Vec3 e = attitude_from_accel(accel_at_rest(truth)).to_euler();
      CHECK_NEAR(rad2deg(e.x), r, 1e-3f);
      CHECK_NEAR(rad2deg(e.y), p, 1e-3f);
    }
  }
}

TEST_CASE("mahony: converges from a 40 deg wrong initial attitude") {
  MahonyParams mp;
  mp.kp = 1.0f;
  mp.ki = 0.0f;
  MahonyFilter f(mp);
  const Quat truth = Quat::from_euler(deg2rad(30), deg2rad(-25), deg2rad(10));
  f.reset(Quat::identity());
  REQUIRE(tilt_error_deg(f.attitude(), truth) > 35.0f);

  std::mt19937 rng(1);
  std::normal_distribution<float> n_g(0.0f, 0.003f), n_a(0.0f, 0.05f);
  const float dt = 0.001f;
  float err_1s = 0, err_5s = 0;
  for (int i = 1; i <= 5000; ++i) {
    const Vec3 gyro{n_g(rng), n_g(rng), n_g(rng)};
    const Vec3 acc = accel_at_rest(truth) + Vec3{n_a(rng), n_a(rng), n_a(rng)};
    f.update(gyro, acc, dt);
    if (i == 1000) err_1s = tilt_error_deg(f.attitude(), truth);
    if (i == 5000) err_5s = tilt_error_deg(f.attitude(), truth);
  }
  // Mahony with kp = 1 has a ~1 s tilt time constant.
  CHECK(err_1s < 0.5f * 40.0f);
  CHECK(err_5s < 0.5f);
}

TEST_CASE("mahony: estimates constant gyro bias on roll/pitch axes") {
  MahonyParams mp;
  mp.kp = 1.0f;
  mp.ki = 0.1f;
  MahonyFilter f(mp);
  const Quat truth = Quat::from_euler(deg2rad(5), deg2rad(-8), 0);
  f.reset(truth);
  const Vec3 bias{0.02f, -0.015f, 0.0f};  // ~1 deg/s
  for (int i = 0; i < 60000; ++i) f.update(bias, accel_at_rest(truth), 0.001f);
  CHECK_NEAR(f.gyro_bias().x, bias.x, 2e-3f);
  CHECK_NEAR(f.gyro_bias().y, bias.y, 2e-3f);
  CHECK(tilt_error_deg(f.attitude(), truth) < 0.2f);
}

TEST_CASE("mahony: tracks rotation from gyro, rejects implausible accel") {
  MahonyFilter f;
  f.reset(Quat::identity());
  // 3 g of linear acceleration: correction must be skipped.
  f.update({0, 0, 0}, {0, 0, -3.0f * kGravity}, 0.001f);
  CHECK(!f.accel_used());
  // Pure gyro: 45 deg/s roll for 1 s with matching accel.
  Quat truth;
  const Vec3 w{deg2rad(45), 0, 0};
  for (int i = 0; i < 1000; ++i) {
    truth = (truth * Quat::from_rotation_vector(w * 0.001f)).normalized();
    f.update(w, accel_at_rest(truth), 0.001f);
  }
  CHECK(f.accel_used());
  CHECK_NEAR(rad2deg(f.attitude().to_euler().x), 45.0f, 0.2f);
}

TEST_CASE("complementary: converges from wrong initial attitude") {
  ComplementaryParams cp;
  cp.tau = 0.5f;
  ComplementaryFilter f(cp);
  const Quat truth = Quat::from_euler(deg2rad(-20), deg2rad(35), 0);
  f.reset(Quat::identity());
  for (int i = 0; i < 4000; ++i) f.update({0, 0, 0}, accel_at_rest(truth), 0.001f);
  const Vec3 e = f.attitude().to_euler();
  CHECK_NEAR(rad2deg(e.x), -20.0f, 0.1f);
  CHECK_NEAR(rad2deg(e.y), 35.0f, 0.1f);
}

TEST_CASE("complementary: gyro integration with euler kinematics") {
  ComplementaryFilter f;
  // Tilted 30 deg in roll, rotate about body z: yaw rate != body r.
  const Quat q0 = Quat::from_euler(deg2rad(30), 0, 0);
  f.reset(q0);
  Quat truth = q0;
  const Vec3 w{0, 0, deg2rad(60)};
  for (int i = 0; i < 500; ++i) {
    truth = (truth * Quat::from_rotation_vector(w * 0.001f)).normalized();
    f.update(w, accel_at_rest(truth), 0.001f);
  }
  CHECK(rad2deg(f.attitude().angle_to(truth)) < 0.5f);
}

TEST_CASE("gyro calibrator: averages offset, restarts on motion") {
  GyroCalibrator cal(200, 0.05f);
  const Vec3 off{0.01f, -0.02f, 0.005f};
  const Vec3 acc{0, 0, -kGravity};
  for (int i = 0; i < 100; ++i) CHECK(!cal.add(off, acc));
  cal.add(off + Vec3{0.2f, 0, 0}, acc);  // bump
  CHECK(cal.restarts() == 1u);
  bool done = false;
  for (int i = 0; i < 200; ++i) done = cal.add(off, acc);
  CHECK(done);
  CHECK_NEAR(cal.gyro_offset().y, off.y, 1e-6f);
  CHECK_NEAR(cal.mean_accel().z, -kGravity, 1e-4f);
  GyroCalibrator disabled(0);
  CHECK(disabled.add({1, 1, 1}, acc));
}
