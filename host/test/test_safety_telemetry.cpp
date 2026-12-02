// SPDX-License-Identifier: MIT
#include <cstring>

#include "attitude_core/flight_core.hpp"
#include "attitude_core/math_util.hpp"
#include "attitude_core/safety.hpp"
#include "attitude_core/telemetry.hpp"
#include "harness.hpp"

using namespace attcore;

namespace {

SafetyInputs good_inputs(uint64_t t_us) {
  SafetyInputs in;
  in.now_us = t_us;
  in.imu_ok = true;
  in.ready = true;
  in.link_ok = true;
  in.tilt_rad = 0.02f;
  in.throttle = 0.0f;
  return in;
}

// Arm a Safety instance: switch low then high.
void arm(Safety& s, uint64_t& t) {
  SafetyInputs in = good_inputs(t);
  in.arm_switch = false;
  s.update(in);
  in.now_us = (t += 1000);
  in.arm_switch = true;
  s.update(in);
}

}  // namespace

TEST_CASE("safety: arms only on a rising edge with preconditions met") {
  Safety s;
  uint64_t t = 0;
  SafetyInputs in = good_inputs(t);
  in.arm_switch = true;  // switch already on at boot -> must not arm
  CHECK(s.update(in) == ArmState::kDisarmed);
  arm(s, t);
  CHECK(s.state() == ArmState::kArmed);
}

TEST_CASE("safety: each precondition blocks arming") {
  struct Case {
    void (*mutate)(SafetyInputs&);
    uint8_t expect;
  };
  const Case cases[] = {
      {[](SafetyInputs& i) { i.kill_switch = true; }, kRejKillSwitch},
      {[](SafetyInputs& i) { i.throttle = 0.3f; }, kRejThrottle},
      {[](SafetyInputs& i) { i.tilt_rad = deg2rad(40); }, kRejTilt},
      {[](SafetyInputs& i) { i.imu_ok = false; }, kRejImu},
      {[](SafetyInputs& i) { i.ready = false; }, kRejNotReady},
      {[](SafetyInputs& i) { i.link_ok = false; }, kRejNoLink},
  };
  for (const Case& c : cases) {
    Safety s;
    SafetyInputs in = good_inputs(0);
    c.mutate(in);
    in.arm_switch = false;
    s.update(in);
    in.arm_switch = true;
    CHECK(s.update(in) == ArmState::kDisarmed);
    CHECK(s.arm_reject() & c.expect);
  }
}

TEST_CASE("safety: kill switch cuts immediately and latches") {
  Safety s;
  uint64_t t = 0;
  arm(s, t);
  SafetyInputs in = good_inputs(t += 1000);
  in.arm_switch = true;
  in.kill_switch = true;
  CHECK(s.update(in) == ArmState::kFailsafe);
  CHECK(s.failsafe_flags() & kFsKillSwitch);
  // Releasing the kill switch alone does not re-arm.
  in.kill_switch = false;
  CHECK(s.update(in) == ArmState::kFailsafe);
  in.arm_switch = false;
  CHECK(s.update(in) == ArmState::kDisarmed);
}

TEST_CASE("safety: IMU timeout and tilt limit cut motors") {
  {
    Safety s;
    uint64_t t = 0;
    arm(s, t);
    SafetyInputs in = good_inputs(t += 1000);
    in.arm_switch = true;
    in.imu_ok = false;
    CHECK(s.update(in) == ArmState::kFailsafe);
    CHECK(s.failsafe_flags() == kFsImuTimeout);
  }
  {
    Safety s;
    uint64_t t = 0;
    arm(s, t);
    SafetyInputs in = good_inputs(t += 1000);
    in.arm_switch = true;
    in.tilt_rad = deg2rad(65);
    CHECK(s.update(in) == ArmState::kFailsafe);
    CHECK(s.failsafe_flags() == kFsTiltLimit);
  }
}

TEST_CASE("safety: link loss ramps throttle down, then cuts") {
  SafetyConfig cfg;
  cfg.link_loss_ramp_s = 2.0f;
  Safety s(cfg);
  uint64_t t = 0;
  arm(s, t);
  SafetyInputs in = good_inputs(t);
  in.arm_switch = true;
  in.link_ok = false;
  in.now_us = 1'000'000;
  CHECK(s.update(in) == ArmState::kArmed);
  CHECK(s.link_loss_active());
  in.now_us = 2'000'000;  // 1 s into the 2 s ramp
  s.update(in);
  CHECK_NEAR(s.throttle_scale(), 0.5f, 1e-3f);
  in.link_ok = true;  // link returns: landing stays latched
  in.now_us = 2'500'000;
  s.update(in);
  CHECK(s.link_loss_active());
  in.now_us = 3'000'001;
  CHECK(s.update(in) == ArmState::kFailsafe);
  CHECK(s.failsafe_flags() & kFsLinkLoss);
}

TEST_CASE("flight core: calibrates, arms, mixes, and times out on IMU loss") {
  FlightCoreConfig cfg;
  cfg.gyro_cal_samples = 100;
  FlightCore core(cfg);
  PilotCommand cmd;
  ImuSample imu;
  imu.accel = {0, 0, -kGravity};
  imu.gyro = {0.01f, 0, 0};  // constant offset, removed by calibration
  uint64_t t = 0;
  CoreOutput out;
  for (int i = 0; i < 150; ++i) {
    t += 1000;
    imu.t_us = t;
    cmd.t_us = t;
    out = core.step(&imu, cmd, false, t);
  }
  CHECK(core.ready());
  CHECK(out.state == ArmState::kDisarmed);
  CHECK_NEAR(core.gyro_cal().gyro_offset().x, 0.01f, 1e-6f);
  for (float m : out.motor) CHECK_NEAR(m, 0.0f, 0.0f);

  cmd.arm = true;
  cmd.throttle = 0.0f;
  t += 1000;
  imu.t_us = cmd.t_us = t;
  out = core.step(&imu, cmd, false, t);
  REQUIRE(out.state == ArmState::kArmed);
  for (float m : out.motor) CHECK_NEAR(m, cfg.motor_idle, 1e-6f);  // idle on ground

  cmd.throttle = 0.5f;
  cmd.roll = deg2rad(10);
  t += 1000;
  imu.t_us = cmd.t_us = t;
  out = core.step(&imu, cmd, false, t);
  CHECK(out.ran_control);
  CHECK(out.rate_sp.x > 0.0f);
  CHECK(out.motor[2] > out.motor[0]);  // left side up to roll right

  // No more IMU samples: 25 ms later the core must cut.
  cmd.t_us = t + 25000;
  out = core.step(nullptr, cmd, false, t + 25000);
  CHECK(out.state == ArmState::kFailsafe);
  CHECK(out.failsafe & kFsImuTimeout);
  for (float m : out.motor) CHECK_NEAR(m, 0.0f, 0.0f);
}

TEST_CASE("telemetry: CRC-16/CCITT-FALSE check value") {
  const char* s = "123456789";
  CHECK(crc16_ccitt(reinterpret_cast<const uint8_t*>(s), 9) == 0x29B1);
}

TEST_CASE("telemetry: binary round trip and corruption detection") {
  TelemetryFrame f;
  f.t_ms = 123456;
  f.state = 1;
  f.failsafe = kFsLinkLoss;
  f.mixer_sat = 0x41;
  f.euler_deg = {1.5f, -2.25f, 179.0f};
  f.motor = {0.1f, 0.2f, 0.3f, 0.4f};
  f.loop_max_us = 812;
  uint8_t buf[kTelemetryFrameSize];
  REQUIRE(encode_binary(f, buf, sizeof buf) == kTelemetryFrameSize);
  CHECK(encode_binary(f, buf, 10) == 0u);
  TelemetryFrame g;
  REQUIRE(decode_binary(buf, sizeof buf, g));
  CHECK(g.t_ms == f.t_ms);
  CHECK(g.failsafe == f.failsafe);
  CHECK(g.mixer_sat == 0x41);
  CHECK_NEAR(g.euler_deg[1], -2.25f, 0.0f);
  CHECK_NEAR(g.motor[3], 0.4f, 0.0f);
  CHECK(g.loop_max_us == 812);
  buf[20] ^= 0x01;
  CHECK(!decode_binary(buf, sizeof buf, g));
}

TEST_CASE("telemetry: CSV line matches header column count") {
  TelemetryFrame f;
  char line[256];
  const size_t n = encode_csv(f, line, sizeof line);
  REQUIRE(n > 0);
  auto commas = [](const char* s) {
    int c = 0;
    for (; *s; ++s) c += *s == ',';
    return c;
  };
  CHECK(commas(line) == commas(kCsvHeader));
  CHECK(encode_csv(f, line, 8) == 0u);  // truncation reported
}

TEST_CASE("telemetry: command parser") {
  ParsedCommand c;
  CHECK(parse_command("ARM\n", c) && c.type == CommandType::kArm);
  CHECK(parse_command("  disarm ", c) && c.type == CommandType::kDisarm);
  CHECK(parse_command("hb", c) && c.type == CommandType::kHeartbeat);
  REQUIRE(parse_command("SP 10 -5.5 30 0.42\r\n", c));
  CHECK(c.type == CommandType::kSetpoint);
  CHECK_NEAR(c.pitch_deg, -5.5f, 1e-6f);
  CHECK_NEAR(c.throttle, 0.42f, 1e-6f);
  CHECK(!parse_command("SP 10 -5 30", c));        // missing field
  CHECK(!parse_command("SP 10 -5 30 1.5", c));    // throttle out of range
  CHECK(!parse_command("SP 100 0 0 0", c));       // roll out of range
  CHECK(!parse_command("ARMX", c));
  CHECK(!parse_command("ARM now", c));
  CHECK(!parse_command("", c));
}
