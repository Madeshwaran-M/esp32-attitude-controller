// SPDX-License-Identifier: MIT
// 4 ESC channels on one LEDC timer, 14-bit.
//   PWM400:     1000-2000 us at 400 Hz, ~0.15 us/step
//   OneShot125: 125-250 us at 2 kHz, free-running, not synced to the loop
#pragma once

#include <array>

#include "esp_err.h"

namespace app {

enum class EscProtocol { kPwm400, kOneShot125 };

class EscOutput {
 public:
  esp_err_t init(const std::array<int, 4>& gpios, EscProtocol proto);

  /// Not armed: every channel gets the minimum pulse.
  void write(const std::array<float, 4>& motor, bool armed);
  void stop_all();

 private:
  void write_pulse_us(int ch, float us);

  EscProtocol proto_{EscProtocol::kPwm400};
  float period_us_{2500.0f};
  float min_us_{1000.0f};
  float max_us_{2000.0f};
  bool ready_{false};
};

}  // namespace app
