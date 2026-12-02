// SPDX-License-Identifier: MIT
#include "attitude_core/filters.hpp"
#include "attitude_core/math_util.hpp"
#include "attitude_core/quat.hpp"
#include "harness.hpp"

using namespace attcore;

namespace {
void check_vec(const Vec3& a, const Vec3& b, float tol) {
  CHECK_NEAR(a.x, b.x, tol);
  CHECK_NEAR(a.y, b.y, tol);
  CHECK_NEAR(a.z, b.z, tol);
}
}  // namespace

TEST_CASE("vec3: dot, cross, norm") {
  const Vec3 a{1, 2, 3}, b{-4, 5, 0.5f};
  CHECK_NEAR(a.dot(b), 7.5f, 1e-6f);
  check_vec(Vec3{1, 0, 0}.cross(Vec3{0, 1, 0}), Vec3{0, 0, 1}, 1e-7f);
  CHECK_NEAR(a.cross(b).dot(a), 0.0f, 1e-5f);  // orthogonal to both
  CHECK_NEAR(Vec3(3, 4, 0).norm(), 5.0f, 1e-6f);
  CHECK_NEAR(Vec3{}.normalized().norm(), 0.0f, 0.0f);  // safe on zero
}

TEST_CASE("quat: identity and Hamilton product") {
  const Quat q = Quat::from_euler(0.3f, -0.2f, 1.1f);
  const Quat r = q * Quat::identity();
  CHECK_NEAR(r.w, q.w, 1e-7f);
  CHECK_NEAR(r.x, q.x, 1e-7f);
  // i * j = k
  const Quat k = Quat{0, 1, 0, 0} * Quat{0, 0, 1, 0};
  CHECK_NEAR(k.z, 1.0f, 1e-7f);
  CHECK_NEAR(k.w, 0.0f, 1e-7f);
  // q * q^-1 = identity
  const Quat e = q * q.conjugate();
  CHECK_NEAR(e.w, 1.0f, 1e-6f);
  CHECK_NEAR(e.vec().norm(), 0.0f, 1e-6f);
}

TEST_CASE("quat: rotate matches DCM and inverse") {
  const Quat q = Quat::from_euler(0.4f, 0.7f, -2.0f);
  float R[3][3];
  q.to_dcm(R);
  const Vec3 v{0.3f, -1.2f, 2.5f};
  const Vec3 rv = q.rotate(v);
  const Vec3 mv{R[0][0] * v.x + R[0][1] * v.y + R[0][2] * v.z,
                R[1][0] * v.x + R[1][1] * v.y + R[1][2] * v.z,
                R[2][0] * v.x + R[2][1] * v.y + R[2][2] * v.z};
  check_vec(rv, mv, 1e-5f);
  check_vec(q.rotate_inverse(rv), v, 1e-5f);
  CHECK_NEAR(rv.norm(), v.norm(), 1e-5f);  // rotation preserves length
}

TEST_CASE("quat: frame conventions (FRD body, NED earth)") {
  // Yaw +90 deg: body x (nose) points east (earth +y).
  check_vec(Quat::from_euler(0, 0, deg2rad(90)).rotate({1, 0, 0}), {0, 1, 0}, 1e-6f);
  // Roll +90 deg (right wing down): body y (right) points down (earth +z).
  check_vec(Quat::from_euler(deg2rad(90), 0, 0).rotate({0, 1, 0}), {0, 0, 1}, 1e-6f);
  // Pitch +90 deg (nose up): body x points up (earth -z).
  check_vec(Quat::from_euler(0, deg2rad(90), 0).rotate({1, 0, 0}), {0, 0, -1}, 1e-6f);
}

TEST_CASE("quat: euler round trip over a grid") {
  int n = 0;
  for (float r = -170; r <= 170; r += 34)
    for (float p = -80; p <= 80; p += 20)
      for (float y = -175; y <= 175; y += 35) {
        const Vec3 e = Quat::from_euler(deg2rad(r), deg2rad(p), deg2rad(y)).to_euler();
        CHECK_NEAR(rad2deg(e.x), r, 1e-3f);
        CHECK_NEAR(rad2deg(e.y), p, 1e-3f);
        CHECK_NEAR(rad2deg(e.z), y, 1e-3f);
        ++n;
      }
  CHECK(n > 400);
}

TEST_CASE("quat: exp/log maps and shortest path") {
  const Vec3 rv{0.3f, -0.5f, 1.2f};
  check_vec(Quat::from_rotation_vector(rv).to_rotation_vector(), rv, 1e-5f);
  // Tiny rotations stay unit-norm.
  const Quat small = Quat::from_rotation_vector({1e-8f, 0, 0});
  CHECK_NEAR(small.norm(), 1.0f, 1e-7f);
  // -q is the same rotation: log must return the short (<= pi) vector.
  const Quat q = Quat::from_axis_angle({0, 0, 1}, deg2rad(200));  // = -160 deg
  CHECK_NEAR(rad2deg(q.to_rotation_vector().z), -160.0f, 1e-3f);
  const Quat nq{-q.w, -q.x, -q.y, -q.z};
  CHECK_NEAR(rad2deg(nq.to_rotation_vector().z), -160.0f, 1e-3f);
}

TEST_CASE("quat: integrating constant body rate") {
  // 90 deg/s about body z for 1 s at 1 kHz -> yaw 90 deg.
  Quat q;
  const Vec3 w{0, 0, deg2rad(90)};
  for (int i = 0; i < 1000; ++i) q = (q * Quat::from_rotation_vector(w * 0.001f)).normalized();
  CHECK_NEAR(rad2deg(q.to_euler().z), 90.0f, 1e-2f);
  CHECK_NEAR(q.norm(), 1.0f, 1e-6f);
}

TEST_CASE("quat: tilt angle and angle_to") {
  CHECK_NEAR(rad2deg(Quat::from_euler(deg2rad(30), 0, deg2rad(77)).tilt_angle()), 30.0f, 1e-3f);
  const Quat a = Quat::from_euler(0, 0, deg2rad(10));
  const Quat b = Quat::from_euler(0, 0, deg2rad(-25));
  CHECK_NEAR(rad2deg(a.angle_to(b)), 35.0f, 1e-3f);
}

TEST_CASE("math: wrap_pi") {
  CHECK_NEAR(wrap_pi(deg2rad(190)), deg2rad(-170), 1e-5f);
  CHECK_NEAR(wrap_pi(deg2rad(-190)), deg2rad(170), 1e-5f);
  CHECK_NEAR(wrap_pi(deg2rad(720 + 45)), deg2rad(45), 1e-4f);
}

TEST_CASE("filters: PT1 step response hits 63% at one time constant") {
  const float fc = 10.0f, dt = 1e-4f;
  Pt1Filter f(fc);
  const float tau = 1.0f / (kTwoPi * fc);
  const int n = static_cast<int>(tau / dt);
  float y = 0;
  for (int i = 0; i < n; ++i) y = f.apply(1.0f, dt);
  CHECK_NEAR(y, 0.632f, 0.01f);
}

TEST_CASE("filters: biquad passes DC, attenuates above cutoff") {
  const float fs = 1000.0f;
  BiquadLowPass f(50.0f, fs);
  REQUIRE(f.enabled());
  float y = 0;
  for (int i = 0; i < 500; ++i) y = f.apply(1.0f);
  CHECK_NEAR(y, 1.0f, 1e-4f);
  // 250 Hz sine -> amplitude ~ -24 dB for 2nd order at 5x cutoff (~0.04).
  f.reset(0.0f);
  float peak = 0;
  for (int i = 0; i < 2000; ++i) {
    const float out = f.apply(std::sin(kTwoPi * 250.0f * static_cast<float>(i) / fs));
    if (i > 1000) peak = std::fmax(peak, std::fabs(out));
  }
  CHECK(peak < 0.06f);
  // reset(x) puts the filter in steady state at x.
  f.reset(2.0f);
  CHECK_NEAR(f.apply(2.0f), 2.0f, 1e-5f);
  // Disabled configuration is a pass-through.
  BiquadLowPass off(0.0f, fs);
  CHECK_NEAR(off.apply(3.3f), 3.3f, 0.0f);
}
