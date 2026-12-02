// SPDX-License-Identifier: MIT
#include "attitude_core/telemetry.hpp"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace attcore {

uint16_t crc16_ccitt(const uint8_t* data, size_t len, uint16_t crc) {
  for (size_t i = 0; i < len; ++i) {
    crc = static_cast<uint16_t>(crc ^ (static_cast<uint16_t>(data[i]) << 8));
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x8000u) ? static_cast<uint16_t>((crc << 1) ^ 0x1021u)
                            : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

namespace {

// Byte-by-byte LE so the layout is the same on Xtensa and x86 without packed
// structs or type punning.
class Writer {
 public:
  explicit Writer(uint8_t* p) : p_(p) {}
  void u8(uint8_t v) { *p_++ = v; }
  void u16(uint16_t v) {
    u8(static_cast<uint8_t>(v & 0xFFu));
    u8(static_cast<uint8_t>(v >> 8));
  }
  void u32(uint32_t v) {
    u16(static_cast<uint16_t>(v & 0xFFFFu));
    u16(static_cast<uint16_t>(v >> 16));
  }
  void f32(float v) {
    uint32_t u;
    std::memcpy(&u, &v, sizeof u);
    u32(u);
  }
  template <size_t N>
  void farr(const std::array<float, N>& a) {
    for (float v : a) f32(v);
  }

 private:
  uint8_t* p_;
};

class Reader {
 public:
  explicit Reader(const uint8_t* p) : p_(p) {}
  uint8_t u8() { return *p_++; }
  uint16_t u16() {
    const uint16_t lo = u8();
    return static_cast<uint16_t>(lo | (static_cast<uint16_t>(u8()) << 8));
  }
  uint32_t u32() {
    const uint32_t lo = u16();
    return lo | (static_cast<uint32_t>(u16()) << 16);
  }
  float f32() {
    const uint32_t u = u32();
    float v;
    std::memcpy(&v, &u, sizeof v);
    return v;
  }
  template <size_t N>
  void farr(std::array<float, N>& a) {
    for (float& v : a) v = f32();
  }

 private:
  const uint8_t* p_;
};

}  // namespace

size_t encode_binary(const TelemetryFrame& f, uint8_t* buf, size_t buf_len) {
  if (buf == nullptr || buf_len < kTelemetryFrameSize) return 0;
  buf[0] = kFrameSync0;
  buf[1] = kFrameSync1;
  buf[2] = static_cast<uint8_t>(kTelemetryPayloadSize);
  buf[3] = kMsgAttitude;
  Writer w(buf + 4);
  w.u32(f.t_ms);
  w.u8(f.state);
  w.u8(f.failsafe);
  w.u8(f.arm_reject);
  w.u8(f.mixer_sat);
  w.farr(f.euler_deg);
  w.farr(f.euler_sp_deg);
  w.farr(f.gyro_dps);
  w.farr(f.rate_sp_dps);
  w.farr(f.motor);
  w.u16(f.loop_max_us);
  w.u16(f.imu_errors);
  const uint16_t crc = crc16_ccitt(buf + 2, kTelemetryPayloadSize + 2);
  buf[4 + kTelemetryPayloadSize] = static_cast<uint8_t>(crc & 0xFFu);
  buf[5 + kTelemetryPayloadSize] = static_cast<uint8_t>(crc >> 8);
  return kTelemetryFrameSize;
}

bool decode_binary(const uint8_t* buf, size_t len, TelemetryFrame& out) {
  if (buf == nullptr || len < kTelemetryFrameSize) return false;
  if (buf[0] != kFrameSync0 || buf[1] != kFrameSync1) return false;
  if (buf[2] != kTelemetryPayloadSize || buf[3] != kMsgAttitude) return false;
  const uint16_t crc = crc16_ccitt(buf + 2, kTelemetryPayloadSize + 2);
  const uint16_t rx = static_cast<uint16_t>(buf[4 + kTelemetryPayloadSize] |
                                            (buf[5 + kTelemetryPayloadSize] << 8));
  if (crc != rx) return false;
  Reader r(buf + 4);
  out.t_ms = r.u32();
  out.state = r.u8();
  out.failsafe = r.u8();
  out.arm_reject = r.u8();
  out.mixer_sat = r.u8();
  r.farr(out.euler_deg);
  r.farr(out.euler_sp_deg);
  r.farr(out.gyro_dps);
  r.farr(out.rate_sp_dps);
  r.farr(out.motor);
  out.loop_max_us = r.u16();
  out.imu_errors = r.u16();
  return true;
}

const char* const kCsvHeader =
    "t_ms,state,fs,rej,sat,roll,pitch,yaw,roll_sp,pitch_sp,yaw_sp,"
    "p,q,r,p_sp,q_sp,r_sp,m1,m2,m3,m4,loop_max_us,imu_err";

size_t encode_csv(const TelemetryFrame& f, char* buf, size_t buf_len) {
  const auto d = [](float v) { return static_cast<double>(v); };
  const int n = std::snprintf(
      buf, buf_len,
      "%lu,%u,%u,%u,%u,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,"
      "%.3f,%.3f,%.3f,%.3f,%u,%u\n",
      static_cast<unsigned long>(f.t_ms), unsigned{f.state}, unsigned{f.failsafe},
      unsigned{f.arm_reject}, unsigned{f.mixer_sat}, d(f.euler_deg[0]), d(f.euler_deg[1]),
      d(f.euler_deg[2]), d(f.euler_sp_deg[0]), d(f.euler_sp_deg[1]), d(f.euler_sp_deg[2]),
      d(f.gyro_dps[0]), d(f.gyro_dps[1]), d(f.gyro_dps[2]), d(f.rate_sp_dps[0]),
      d(f.rate_sp_dps[1]), d(f.rate_sp_dps[2]), d(f.motor[0]), d(f.motor[1]), d(f.motor[2]),
      d(f.motor[3]), unsigned{f.loop_max_us}, unsigned{f.imu_errors});
  if (n < 0 || static_cast<size_t>(n) >= buf_len) return 0;
  return static_cast<size_t>(n);
}

namespace {

bool keyword_is(const char*& p, const char* kw) {
  const char* s = p;
  while (*kw != '\0') {
    if (std::toupper(static_cast<unsigned char>(*s)) != *kw) return false;
    ++s;
    ++kw;
  }
  // "ARMX" is not ARM
  if (*s != '\0' && !std::isspace(static_cast<unsigned char>(*s))) return false;
  p = s;
  return true;
}

bool only_space_left(const char* p) {
  while (*p != '\0') {
    if (!std::isspace(static_cast<unsigned char>(*p))) return false;
    ++p;
  }
  return true;
}

bool parse_float(const char*& p, float& v) {
  char* end = nullptr;
  v = std::strtof(p, &end);
  if (end == p || !std::isfinite(v)) return false;
  p = end;
  return true;
}

}  // namespace

bool parse_command(const char* line, ParsedCommand& out) {
  if (line == nullptr) return false;
  const char* p = line;
  while (std::isspace(static_cast<unsigned char>(*p))) ++p;

  ParsedCommand c;
  if (keyword_is(p, "ARM")) {
    c.type = CommandType::kArm;
  } else if (keyword_is(p, "DISARM")) {
    c.type = CommandType::kDisarm;
  } else if (keyword_is(p, "HB")) {
    c.type = CommandType::kHeartbeat;
  } else if (keyword_is(p, "SP")) {
    c.type = CommandType::kSetpoint;
    if (!parse_float(p, c.roll_deg) || !parse_float(p, c.pitch_deg) ||
        !parse_float(p, c.yaw_rate_dps) || !parse_float(p, c.throttle)) {
      return false;
    }
    if (std::fabs(c.roll_deg) > 90.0f || std::fabs(c.pitch_deg) > 90.0f ||
        std::fabs(c.yaw_rate_dps) > 720.0f || c.throttle < 0.0f || c.throttle > 1.0f) {
      return false;
    }
  } else {
    return false;
  }
  if (!only_space_left(p)) return false;
  out = c;
  return true;
}

}  // namespace attcore
