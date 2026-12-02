// SPDX-License-Identifier: MIT
#include <algorithm>

#include "attitude_core/attitude_controller.hpp"
#include "attitude_core/math_util.hpp"
#include "attitude_core/mixer.hpp"
#include "attitude_core/pid.hpp"
#include "harness.hpp"

using namespace attcore;

TEST_CASE("pid: proportional and integral action") {
  PidGains g;
  g.kp = 2.0f;
  g.ki = 1.0f;
  g.i_limit = 10.0f;
  g.out_limit = 100.0f;
  Pid pid(g);
  CHECK_NEAR(pid.update(1.0f, 0.0f, 0.01f), 2.0f + 0.01f, 1e-5f);
  for (int i = 0; i < 99; ++i) pid.update(1.0f, 0.0f, 0.01f);
  CHECK_NEAR(pid.integrator(), 1.0f, 1e-4f);  // ki * e * t = 1 * 1 * 1 s
}

TEST_CASE("pid: no derivative kick on setpoint step") {
  PidGains g;
  g.kp = 0.0f;
  g.kd = 1.0f;
  g.d_lpf_hz = 0.0f;
  Pid pid(g);
  pid.update(0.0f, 0.0f, 0.001f);
  CHECK_NEAR(pid.update(100.0f, 0.0f, 0.001f), 0.0f, 0.0f);  // D on measurement
  // A measurement change does produce D action (opposing the motion).
  CHECK(pid.update(100.0f, 0.001f, 0.001f) < 0.0f);
}

TEST_CASE("pid: D-term low-pass attenuates measurement noise") {
  PidGains g;
  g.kd = 0.01f;
  PidGains g_raw = g;
  g.d_lpf_hz = 30.0f;
  g_raw.d_lpf_hz = 0.0f;
  Pid filt(g), raw(g_raw);
  float pk_f = 0, pk_r = 0;
  for (int i = 0; i < 2000; ++i) {
    const float meas = 0.01f * ((i & 1) ? 1.0f : -1.0f);  // 500 Hz chatter
    const float a = std::fabs(filt.update(0, meas, 0.001f));
    const float b = std::fabs(raw.update(0, meas, 0.001f));
    if (i > 100) {
      pk_f = std::max(pk_f, a);
      pk_r = std::max(pk_r, b);
    }
  }
  CHECK(pk_f < 0.1f * pk_r);
}

TEST_CASE("pid: anti-windup bounds integrator while output saturated") {
  PidGains g;
  g.kp = 0.5f;
  g.ki = 2.0f;
  g.i_limit = 0.4f;
  g.out_limit = 1.0f;
  Pid aw(g);
  g.anti_windup = false;
  Pid naive(g);
  // Large persistent error for 5 s: output pinned at the limit.
  for (int i = 0; i < 5000; ++i) {
    aw.update(10.0f, 0.0f, 0.001f);
    naive.update(10.0f, 0.0f, 0.001f);
  }
  CHECK(std::fabs(aw.integrator()) <= 0.4f + 1e-6f);
  CHECK(naive.integrator() > 50.0f);  // wound up
  // Error reverses: anti-windup output responds immediately, naive is stuck.
  const float out_aw = aw.update(-0.5f, 0.0f, 0.001f);
  const float out_naive = naive.update(-0.5f, 0.0f, 0.001f);
  CHECK(out_aw < 0.2f);
  CHECK_NEAR(out_naive, 1.0f, 1e-6f);
}

TEST_CASE("pid: integrator freezes on mixer saturation flags") {
  PidGains g;
  g.kp = 0.01f;
  g.ki = 1.0f;
  Pid pid(g);
  for (int i = 0; i < 100; ++i) pid.update(1.0f, 0.0f, 0.001f, /*sat_hi=*/true, false);
  CHECK_NEAR(pid.integrator(), 0.0f, 0.0f);
  // Saturated high but error negative -> unwinding is allowed.
  for (int i = 0; i < 100; ++i) pid.update(-1.0f, 0.0f, 0.001f, true, false);
  CHECK(pid.integrator() < 0.0f);
  pid.reset();
  CHECK_NEAR(pid.integrator(), 0.0f, 0.0f);
}

TEST_CASE("mixer: pure thrust gives equal motors") {
  QuadXMixer m;
  const MixerOutput o = m.mix(0.4f, {});
  for (float v : o.motor) CHECK_NEAR(v, 0.4f, 1e-6f);
  CHECK(!o.sat.any());
}

TEST_CASE("mixer: torque signs match FRD body axes") {
  QuadXMixer m;
  // +roll (right wing down) -> left motors (M2 RL, M3 FL) up.
  MixerOutput o = m.mix(0.5f, {0.1f, 0, 0});
  CHECK(o.motor[1] > 0.5f && o.motor[2] > 0.5f && o.motor[0] < 0.5f && o.motor[3] < 0.5f);
  // +pitch (nose up) -> front motors (M1 FR, M3 FL) up.
  o = m.mix(0.5f, {0, 0.1f, 0});
  CHECK(o.motor[0] > 0.5f && o.motor[2] > 0.5f && o.motor[1] < 0.5f && o.motor[3] < 0.5f);
  // +yaw (nose right) -> CCW props (M1, M2) up.
  o = m.mix(0.5f, {0, 0, 0.1f});
  CHECK(o.motor[0] > 0.5f && o.motor[1] > 0.5f && o.motor[2] < 0.5f && o.motor[3] < 0.5f);
  // Average thrust preserved when unsaturated.
  float sum = 0;
  for (float v : o.motor) sum += v;
  CHECK_NEAR(sum / 4.0f, 0.5f, 1e-6f);
}

TEST_CASE("mixer: high throttle keeps full roll authority by lowering thrust") {
  QuadXMixer m;
  const MixerOutput o = m.mix(0.95f, {0.2f, 0, 0});
  for (float v : o.motor) CHECK(v >= 0.0f && v <= 1.0f);
  // Differential is intact: left - right = 2 * 0.2
  CHECK_NEAR(o.motor[2] - o.motor[0], 0.4f, 1e-5f);
  CHECK(o.sat.thrust_adjusted);
  CHECK(!o.sat.hi[0]);
  CHECK_NEAR(*std::max_element(o.motor.begin(), o.motor.end()), 1.0f, 1e-6f);
}

TEST_CASE("mixer: zero throttle still produces torque (air-mode)") {
  QuadXMixer m;
  const MixerOutput o = m.mix(0.0f, {0, -0.1f, 0});
  CHECK_NEAR(o.motor[1] - o.motor[0], 0.2f, 1e-5f);
  CHECK_NEAR(*std::min_element(o.motor.begin(), o.motor.end()), 0.0f, 1e-6f);
}

TEST_CASE("mixer: oversized roll+pitch is scaled and flagged") {
  QuadXMixer m;
  const MixerOutput o = m.mix(0.5f, {0.6f, 0.6f, 0});  // span 2.4 > 1
  for (float v : o.motor) CHECK(v >= 0.0f && v <= 1.0f);
  CHECK(o.sat.hi[0] && o.sat.hi[1]);
  CHECK(!o.sat.lo[0]);
  // Direction preserved: roll/pitch ratio stays 1:1 -> M3 (FL) max, M4 (RR) min.
  CHECK_NEAR(o.motor[2], 1.0f, 1e-5f);
  CHECK_NEAR(o.motor[3], 0.0f, 1e-5f);
}

TEST_CASE("mixer: yaw is the first to be clipped") {
  QuadXMixer m;
  const MixerOutput o = m.mix(0.5f, {0.3f, 0.0f, 0.5f});
  for (float v : o.motor) CHECK(v >= -1e-6f && v <= 1.0f + 1e-6f);
  CHECK(o.sat.hi[2]);
  CHECK(!o.sat.hi[0]);
  // roll differential intact (M3 FL and M1 FR differ by 2*0.3 minus yaw parts)
  const float roll_diff = (o.motor[1] + o.motor[2]) - (o.motor[0] + o.motor[3]);
  CHECK_NEAR(roll_diff, 4.0f * 0.3f, 1e-5f);
  CHECK(o.sat.bits() & (1u << 2));
}

TEST_CASE("attitude ctrl: error direction and magnitude") {
  AttitudeControllerConfig cfg;
  cfg.angle_p = {5, 5, 3};
  cfg.max_rate = {10, 10, 10};
  AttitudeController c(cfg);
  const Vec3 sp = c.angle_step(Quat::identity(), Quat::from_euler(deg2rad(10), 0, 0));
  CHECK_NEAR(sp.x, 5.0f * deg2rad(10), 1e-4f);
  CHECK_NEAR(sp.y, 0.0f, 1e-6f);
  const Vec3 sp2 = c.angle_step(Quat::identity(), Quat::from_euler(0, deg2rad(-20), 0));
  CHECK_NEAR(sp2.y, -5.0f * deg2rad(20), 1e-4f);
}

TEST_CASE("attitude ctrl: yaw takes the shortest way round") {
  AttitudeController c;
  const Quat q = Quat::from_euler(0, 0, deg2rad(170));
  const Vec3 sp = c.angle_step(q, Quat::from_euler(0, 0, deg2rad(-170)));
  CHECK(sp.z > 0.0f);  // +20 deg, not -340 deg
  CHECK_NEAR(c.attitude_error().z, deg2rad(20), 1e-4f);
}

TEST_CASE("attitude ctrl: error is expressed in body frame") {
  // Vehicle yawed 90 deg; setpoint asks for extra roll about the *body* x.
  AttitudeController c;
  const Quat q = Quat::from_euler(0, 0, deg2rad(90));
  const Quat q_sp = Quat::from_euler(deg2rad(10), 0, deg2rad(90));
  c.angle_step(q, q_sp);
  CHECK_NEAR(c.attitude_error().x, deg2rad(10), 1e-4f);
  CHECK_NEAR(c.attitude_error().y, 0.0f, 1e-5f);
}

TEST_CASE("attitude ctrl: rate setpoint clamp") {
  AttitudeController c;
  const Vec3 sp = c.angle_step(Quat::identity(), Quat::from_euler(deg2rad(80), 0, 0));
  CHECK_NEAR(sp.x, c.config().max_rate.x, 1e-6f);
}
