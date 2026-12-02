// SPDX-License-Identifier: MIT
// Telemetry encoding and command parsing. No transport in here.
//
// Binary frame, little-endian:
//   A5 5A len msg_id payload[len] crc_lo crc_hi
// CRC-16/CCITT-FALSE over len, msg_id and payload.
//
// Commands are ASCII lines, keyword case doesn't matter:
//   ARM | DISARM | HB
//   SP <roll_deg> <pitch_deg> <yaw_rate_dps> <throttle 0..1>
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace attcore {

constexpr uint8_t kFrameSync0 = 0xA5;
constexpr uint8_t kFrameSync1 = 0x5A;
constexpr uint8_t kMsgAttitude = 0x01;
constexpr size_t kFrameOverhead = 6;

uint16_t crc16_ccitt(const uint8_t* data, size_t len, uint16_t crc = 0xFFFF);

struct TelemetryFrame {
  uint32_t t_ms{0};
  uint8_t state{0};
  uint8_t failsafe{0};
  uint8_t arm_reject{0};
  uint8_t mixer_sat{0};
  std::array<float, 3> euler_deg{};
  std::array<float, 3> euler_sp_deg{};
  std::array<float, 3> gyro_dps{};
  std::array<float, 3> rate_sp_dps{};
  std::array<float, 4> motor{};
  uint16_t loop_max_us{0};
  uint16_t imu_errors{0};
};

constexpr size_t kTelemetryPayloadSize = 4 + 4 + 12 * 4 + 4 * 4 + 2 + 2;  // 76
constexpr size_t kTelemetryFrameSize = kTelemetryPayloadSize + kFrameOverhead;

/// Returns bytes written, 0 if buf is too small.
size_t encode_binary(const TelemetryFrame& f, uint8_t* buf, size_t buf_len);
/// Expects a whole frame at buf[0].
bool decode_binary(const uint8_t* buf, size_t len, TelemetryFrame& out);

extern const char* const kCsvHeader;
/// 0 if it didn't fit.
size_t encode_csv(const TelemetryFrame& f, char* buf, size_t buf_len);

enum class CommandType : uint8_t { kNone, kArm, kDisarm, kHeartbeat, kSetpoint };

struct ParsedCommand {
  CommandType type{CommandType::kNone};
  float roll_deg{0.0f};
  float pitch_deg{0.0f};
  float yaw_rate_dps{0.0f};
  float throttle{0.0f};
};

/// Trailing newline optional. Out-of-range values make the line invalid.
bool parse_command(const char* line, ParsedCommand& out);

}  // namespace attcore
