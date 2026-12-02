// SPDX-License-Identifier: MIT
#include "esc_output.hpp"

#include "attitude_core/math_util.hpp"
#include "driver/ledc.h"
#include "esp_log.h"

namespace app {

namespace {
constexpr const char* TAG = "esc";
constexpr ledc_mode_t kMode = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t kTimer = LEDC_TIMER_0;
constexpr ledc_timer_bit_t kRes = LEDC_TIMER_14_BIT;
constexpr uint32_t kMaxDuty = (1u << 14) - 1u;
}  // namespace

esp_err_t EscOutput::init(const std::array<int, 4>& gpios, EscProtocol proto) {
  proto_ = proto;
  uint32_t freq = 400;
  if (proto == EscProtocol::kOneShot125) {
    freq = 2000;
    min_us_ = 125.0f;
    max_us_ = 250.0f;
  } else {
    min_us_ = 1000.0f;
    max_us_ = 2000.0f;
  }
  period_us_ = 1e6f / static_cast<float>(freq);

  ledc_timer_config_t tc = {};
  tc.speed_mode = kMode;
  tc.duty_resolution = kRes;
  tc.timer_num = kTimer;
  tc.freq_hz = freq;
  tc.clk_cfg = LEDC_AUTO_CLK;
  esp_err_t err = ledc_timer_config(&tc);
  if (err != ESP_OK) return err;

  for (int i = 0; i < 4; ++i) {
    ledc_channel_config_t cc = {};
    cc.gpio_num = gpios[static_cast<size_t>(i)];
    cc.speed_mode = kMode;
    cc.channel = static_cast<ledc_channel_t>(LEDC_CHANNEL_0 + i);
    cc.intr_type = LEDC_INTR_DISABLE;
    cc.timer_sel = kTimer;
    cc.duty = 0;
    cc.hpoint = 0;
    err = ledc_channel_config(&cc);
    if (err != ESP_OK) return err;
  }
  ready_ = true;
  stop_all();
  ESP_LOGI(TAG, "%s on GPIO %d %d %d %d", proto == EscProtocol::kOneShot125 ? "OneShot125" : "PWM 400 Hz",
           gpios[0], gpios[1], gpios[2], gpios[3]);
  return ESP_OK;
}

void EscOutput::write_pulse_us(int ch, float us) {
  if (!ready_) return;
  const float frac = attcore::clamp(us / period_us_, 0.0f, 1.0f);
  const uint32_t duty = static_cast<uint32_t>(frac * static_cast<float>(kMaxDuty) + 0.5f);
  const auto c = static_cast<ledc_channel_t>(LEDC_CHANNEL_0 + ch);
  ledc_set_duty(kMode, c, duty);
  ledc_update_duty(kMode, c);  // takes effect at the next period, no runt pulse
}

void EscOutput::write(const std::array<float, 4>& motor, bool armed) {
  for (int i = 0; i < 4; ++i) {
    const float m = armed ? attcore::clamp(motor[static_cast<size_t>(i)], 0.0f, 1.0f) : 0.0f;
    write_pulse_us(i, min_us_ + m * (max_us_ - min_us_));
  }
}

void EscOutput::stop_all() {
  for (int i = 0; i < 4; ++i) write_pulse_us(i, min_us_);
}

}  // namespace app
