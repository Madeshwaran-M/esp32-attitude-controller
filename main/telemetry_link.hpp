// SPDX-License-Identifier: MIT
// UART transport: outgoing telemetry frames, incoming ASCII command lines.
#pragma once

#include <cstddef>
#include <cstdint>

#include "attitude_core/telemetry.hpp"
#include "esp_err.h"

namespace app {

class TelemetryLink {
 public:
  esp_err_t init(int uart_num, int tx, int rx, int baud);

  /// Doesn't block, the UART driver's TX ring buffer takes the frame.
  void send(const attcore::TelemetryFrame& f, bool binary);
  void send_text(const char* s);

  /// Non-blocking. True when a complete, valid line was parsed.
  bool poll_command(attcore::ParsedCommand& cmd);

 private:
  int uart_{0};
  char line_[96]{};
  size_t len_{0};
  bool overflow_{false};
};

}  // namespace app
