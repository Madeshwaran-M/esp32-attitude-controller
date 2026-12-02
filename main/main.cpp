// SPDX-License-Identifier: MIT
// App layer: tasks, drivers and wiring. The flight logic is all in
// components/attitude_core.
//
//   esp_timer 1 kHz --notify--> imu_task      (core 1, prio 22)  I2C burst read
//                                  | xQueueOverwrite (depth 1, latest sample wins)
//                                  v
//                               control_task  (core 1, prio 21)  FlightCore::step
//                                  |  -> LEDC ESC outputs
//                                  |  -> snapshot (spinlock)
//                                  v
//                               telem_task    (core 0, prio 5)   50 Hz UART out,
//                                                               ASCII commands in
#include <array>
#include <cstdio>

#include "attitude_core/attitude_core.hpp"
#include "driver/gpio.h"
#include "esc_output.hpp"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "imu_driver.hpp"
#include "sdkconfig.h"
#include "telemetry_link.hpp"

using namespace attcore;

namespace {

constexpr const char* TAG = "att";

#if CONFIG_ATT_IMU_ROT_90
constexpr int kImuYawDeg = 90;
#elif CONFIG_ATT_IMU_ROT_180
constexpr int kImuYawDeg = 180;
#elif CONFIG_ATT_IMU_ROT_270
constexpr int kImuYawDeg = 270;
#else
constexpr int kImuYawDeg = 0;
#endif

#if CONFIG_ATT_TELEM_BINARY
constexpr bool kTelemBinary = true;
#else
constexpr bool kTelemBinary = false;
#endif

FlightCoreConfig make_core_config() {
  FlightCoreConfig c;
#if CONFIG_ATT_EST_COMPLEMENTARY
  c.estimator = EstimatorType::kComplementary;
#else
  c.estimator = EstimatorType::kMahony;
#endif
  c.mahony.kp = CONFIG_ATT_MAHONY_KP_X100 / 100.0f;
  c.mahony.ki = CONFIG_ATT_MAHONY_KI_X1000 / 1000.0f;
  c.complementary.tau = CONFIG_ATT_COMP_TAU_MS / 1000.0f;

  auto& ctl = c.control;
  ctl.angle_p = {CONFIG_ATT_ANGLE_P_RP_X100 / 100.0f, CONFIG_ATT_ANGLE_P_RP_X100 / 100.0f,
                 CONFIG_ATT_ANGLE_P_YAW_X100 / 100.0f};
  ctl.max_rate = {deg2rad(CONFIG_ATT_MAX_RATE_RP_DPS), deg2rad(CONFIG_ATT_MAX_RATE_RP_DPS),
                  deg2rad(CONFIG_ATT_MAX_RATE_YAW_DPS)};
  for (int i = 0; i < 2; ++i) {
    PidGains& g = ctl.rate[static_cast<size_t>(i)];
    g.kp = CONFIG_ATT_RATE_RP_KP_X10000 / 10000.0f;
    g.ki = CONFIG_ATT_RATE_RP_KI_X10000 / 10000.0f;
    g.kd = CONFIG_ATT_RATE_RP_KD_X100000 / 100000.0f;
    g.d_lpf_hz = static_cast<float>(CONFIG_ATT_DTERM_LPF_HZ);
  }
  ctl.rate[2].kp = CONFIG_ATT_RATE_YAW_KP_X10000 / 10000.0f;
  ctl.rate[2].ki = CONFIG_ATT_RATE_YAW_KI_X10000 / 10000.0f;

  c.gyro_lpf_hz = static_cast<float>(CONFIG_ATT_GYRO_LPF_HZ);
  c.max_tilt_cmd_rad = deg2rad(CONFIG_ATT_MAX_TILT_CMD_DEG);
  c.motor_idle = CONFIG_ATT_MOTOR_IDLE_PCT / 100.0f;
  c.safety.imu_timeout_us = CONFIG_ATT_IMU_TIMEOUT_MS * 1000u;
  c.safety.tilt_limit_rad = deg2rad(CONFIG_ATT_TILT_LIMIT_DEG);
  c.safety.link_timeout_us = CONFIG_ATT_LINK_TIMEOUT_MS * 1000u;
  c.safety.link_loss_ramp_s = CONFIG_ATT_LINK_RAMP_MS / 1000.0f;
  return c;
}

struct ImuMsg {
  ImuSample sample;
};

QueueHandle_t g_imu_queue = nullptr;
TaskHandle_t g_imu_task = nullptr;

portMUX_TYPE g_cmd_lock = portMUX_INITIALIZER_UNLOCKED;
PilotCommand g_cmd;  // telem_task writes, control_task reads

portMUX_TYPE g_snap_lock = portMUX_INITIALIZER_UNLOCKED;
struct Snapshot {
  CoreOutput out;
  uint32_t loop_max_us{0};
  uint32_t imu_errors{0};
} g_snap;

volatile uint32_t g_imu_errors = 0;

FlightCore g_core;  // static, nothing on the heap in the control path
app::EscOutput g_esc;
app::I2cBus g_i2c;
#if CONFIG_ATT_IMU_ICM42688
app::Icm42688 g_imu;
#else
app::Mpu6050 g_imu;
#endif
app::TelemetryLink g_link;

bool kill_asserted() {
  const int level = gpio_get_level(static_cast<gpio_num_t>(CONFIG_ATT_KILL_GPIO));
#if CONFIG_ATT_KILL_ACTIVE_HIGH
  return level == 1;
#else
  return level == 0;
#endif
}

void imu_timer_cb(void*) {
  if (g_imu_task) xTaskNotifyGive(g_imu_task);
}

void imu_task(void*) {
  app::ImuReading r;
  for (;;) {
    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10)) == 0) continue;
    const int64_t t = esp_timer_get_time();
    if (g_imu.read(r) != ESP_OK) {
      g_imu_errors = g_imu_errors + 1;
      continue;  // a run of these trips the IMU-timeout failsafe in the core
    }
    ImuMsg m;
    m.sample.gyro = app::sensor_to_body(r.gyro, kImuYawDeg);
    m.sample.accel = app::sensor_to_body(r.accel, kImuYawDeg);
    m.sample.t_us = static_cast<uint64_t>(t);
    xQueueOverwrite(g_imu_queue, &m);
  }
}

void control_task(void*) {
  ImuMsg m;
  uint32_t loop_max = 0;
  for (;;) {
    // The timeout matters: if the IMU dies, step() still runs (with no
    // sample) and the IMU-timeout failsafe can fire.
    const bool fresh = xQueueReceive(g_imu_queue, &m, pdMS_TO_TICKS(5)) == pdTRUE;
    const int64_t t0 = esp_timer_get_time();

    PilotCommand cmd;
    taskENTER_CRITICAL(&g_cmd_lock);
    cmd = g_cmd;
    taskEXIT_CRITICAL(&g_cmd_lock);

    const CoreOutput out = g_core.step(fresh ? &m.sample : nullptr, cmd, kill_asserted(),
                                       static_cast<uint64_t>(t0));
    g_esc.write(out.motor, out.state == ArmState::kArmed);

    const uint32_t dt_us = static_cast<uint32_t>(esp_timer_get_time() - t0);
    if (dt_us > loop_max) loop_max = dt_us;

    taskENTER_CRITICAL(&g_snap_lock);
    g_snap.out = out;
    if (loop_max > g_snap.loop_max_us) g_snap.loop_max_us = loop_max;
    taskEXIT_CRITICAL(&g_snap_lock);
    loop_max = 0;

#if CONFIG_ATT_LED_GPIO >= 0
    // solid = armed, slow = ready, fast = failsafe or calibrating
    const int64_t ms = t0 / 1000;
    int led = 0;
    if (out.state == ArmState::kArmed) led = 1;
    else if (out.state == ArmState::kFailsafe || !g_core.ready()) led = (ms / 100) & 1;
    else led = (ms / 500) & 1;
    gpio_set_level(static_cast<gpio_num_t>(CONFIG_ATT_LED_GPIO), led);
#endif
  }
}

void handle_command(const ParsedCommand& pc) {
  taskENTER_CRITICAL(&g_cmd_lock);
  switch (pc.type) {
    case CommandType::kArm:
      g_cmd.arm = true;
      break;
    case CommandType::kDisarm:
      g_cmd.arm = false;
      break;
    case CommandType::kSetpoint:
      g_cmd.roll = deg2rad(pc.roll_deg);
      g_cmd.pitch = deg2rad(pc.pitch_deg);
      g_cmd.yaw_rate = deg2rad(pc.yaw_rate_dps);
      g_cmd.throttle = pc.throttle;
      break;
    default:
      break;
  }
  g_cmd.t_us = static_cast<uint64_t>(esp_timer_get_time());  // any valid line counts as link alive
  taskEXIT_CRITICAL(&g_cmd_lock);
}

void telem_task(void*) {
  TickType_t wake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / CONFIG_ATT_TELEM_HZ);
  if (!kTelemBinary) {
    g_link.send_text(kCsvHeader);
    g_link.send_text("\n");
  }
  for (;;) {
    ParsedCommand pc;
    while (g_link.poll_command(pc)) handle_command(pc);

    Snapshot s;
    taskENTER_CRITICAL(&g_snap_lock);
    s = g_snap;
    g_snap.loop_max_us = 0;
    taskEXIT_CRITICAL(&g_snap_lock);

    TelemetryFrame f;
    f.t_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);
    f.state = static_cast<uint8_t>(s.out.state);
    f.failsafe = s.out.failsafe;
    f.arm_reject = s.out.arm_reject;
    f.mixer_sat = s.out.sat.bits();
    const Vec3 e = s.out.q.to_euler();
    const Vec3 es = s.out.q_sp.to_euler();
    for (int i = 0; i < 3; ++i) {
      const size_t k = static_cast<size_t>(i);
      f.euler_deg[k] = rad2deg(e[i]);
      f.euler_sp_deg[k] = rad2deg(es[i]);
      f.gyro_dps[k] = rad2deg(s.out.gyro[i]);
      f.rate_sp_dps[k] = rad2deg(s.out.rate_sp[i]);
    }
    f.motor = s.out.motor;
    f.loop_max_us = static_cast<uint16_t>(s.loop_max_us > 0xFFFF ? 0xFFFF : s.loop_max_us);
    f.imu_errors = static_cast<uint16_t>(g_imu_errors & 0xFFFF);
    g_link.send(f, kTelemBinary);

    vTaskDelayUntil(&wake, period);
  }
}

void init_gpio() {
  gpio_config_t kill = {};
  kill.pin_bit_mask = 1ULL << CONFIG_ATT_KILL_GPIO;
  kill.mode = GPIO_MODE_INPUT;
  kill.pull_up_en = GPIO_PULLUP_ENABLE;
  ESP_ERROR_CHECK(gpio_config(&kill));
#if CONFIG_ATT_LED_GPIO >= 0
  gpio_config_t led = {};
  led.pin_bit_mask = 1ULL << CONFIG_ATT_LED_GPIO;
  led.mode = GPIO_MODE_OUTPUT;
  ESP_ERROR_CHECK(gpio_config(&led));
#endif
}

}  // namespace

extern "C" void app_main(void) {
  ESP_LOGI(TAG, "attitude controller, NOT FLIGHT TESTED, REMOVE PROPELLERS");

  // ESCs first so they see a stop pulse as early as possible.
#if CONFIG_ATT_ESC_ONESHOT125
  const auto proto = app::EscProtocol::kOneShot125;
#else
  const auto proto = app::EscProtocol::kPwm400;
#endif
  ESP_ERROR_CHECK(g_esc.init({CONFIG_ATT_ESC1_GPIO, CONFIG_ATT_ESC2_GPIO, CONFIG_ATT_ESC3_GPIO,
                              CONFIG_ATT_ESC4_GPIO},
                             proto));
  init_gpio();

  g_core.configure(make_core_config());

  ESP_ERROR_CHECK(g_i2c.init(CONFIG_ATT_I2C_SDA, CONFIG_ATT_I2C_SCL));
  esp_err_t err = g_imu.init(g_i2c, CONFIG_ATT_IMU_ADDR, CONFIG_ATT_I2C_HZ);
  if (err != ESP_OK) {
    // No IMU, no arming. ESCs stay at stop.
    for (;;) {
      ESP_LOGE(TAG, "%s init failed: %s", g_imu.name(), esp_err_to_name(err));
      vTaskDelay(pdMS_TO_TICKS(2000));
    }
  }

  ESP_ERROR_CHECK(g_link.init(CONFIG_ATT_UART_NUM, CONFIG_ATT_UART_TX, CONFIG_ATT_UART_RX,
                              CONFIG_ATT_UART_BAUD));

  g_imu_queue = xQueueCreate(1, sizeof(ImuMsg));
  configASSERT(g_imu_queue);

  xTaskCreatePinnedToCore(control_task, "control", 6144, nullptr, 21, nullptr, 1);
  xTaskCreatePinnedToCore(imu_task, "imu", 4096, nullptr, 22, &g_imu_task, 1);
  xTaskCreatePinnedToCore(telem_task, "telem", 4096, nullptr, 5, nullptr, 0);

  esp_timer_create_args_t targs = {};
  targs.callback = &imu_timer_cb;
  targs.name = "imu_1khz";
  esp_timer_handle_t timer = nullptr;
  ESP_ERROR_CHECK(esp_timer_create(&targs, &timer));
  ESP_ERROR_CHECK(esp_timer_start_periodic(timer, 1000));

  ESP_LOGI(TAG, "running: %s, keep still for gyro calibration", g_imu.name());
}
