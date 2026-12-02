// SPDX-License-Identifier: MIT
#include "telemetry_link.hpp"

#include <cstring>

#include "driver/uart.h"

namespace app {

esp_err_t TelemetryLink::init(int uart_num, int tx, int rx, int baud) {
  uart_ = uart_num;
  const auto port = static_cast<uart_port_t>(uart_num);
  uart_config_t cfg = {};
  cfg.baud_rate = baud;
  cfg.data_bits = UART_DATA_8_BITS;
  cfg.parity = UART_PARITY_DISABLE;
  cfg.stop_bits = UART_STOP_BITS_1;
  cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  cfg.source_clk = UART_SCLK_DEFAULT;
  esp_err_t err = uart_driver_install(port, 512, 2048, 0, nullptr, 0);
  if (err != ESP_OK) return err;
  err = uart_param_config(port, &cfg);
  if (err != ESP_OK) return err;
  return uart_set_pin(port, tx, rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

void TelemetryLink::send(const attcore::TelemetryFrame& f, bool binary) {
  if (binary) {
    uint8_t buf[attcore::kTelemetryFrameSize];
    const size_t n = attcore::encode_binary(f, buf, sizeof buf);
    if (n) uart_write_bytes(static_cast<uart_port_t>(uart_), buf, n);
  } else {
    char buf[200];
    const size_t n = attcore::encode_csv(f, buf, sizeof buf);
    if (n) uart_write_bytes(static_cast<uart_port_t>(uart_), buf, n);
  }
}

void TelemetryLink::send_text(const char* s) {
  uart_write_bytes(static_cast<uart_port_t>(uart_), s, std::strlen(s));
}

bool TelemetryLink::poll_command(attcore::ParsedCommand& cmd) {
  uint8_t c;
  while (uart_read_bytes(static_cast<uart_port_t>(uart_), &c, 1, 0) == 1) {
    if (c == '\n' || c == '\r') {
      if (len_ == 0) continue;
      line_[len_] = '\0';
      const bool bad = overflow_;
      len_ = 0;
      overflow_ = false;
      if (!bad && attcore::parse_command(line_, cmd)) return true;
      continue;
    }
    if (len_ + 1 < sizeof line_) {
      line_[len_++] = static_cast<char>(c);
    } else {
      overflow_ = true;  // drop the whole over-long line
    }
  }
  return false;
}

}  // namespace app
