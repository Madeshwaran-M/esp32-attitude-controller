// SPDX-License-Identifier: MIT
#include "imu_driver.hpp"

#include "attitude_core/math_util.hpp"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace app {

namespace {

constexpr const char* TAG = "imu";
constexpr int kXferTimeoutMs = 2;  // a 14-byte burst at 400 kHz takes ~0.4 ms

// Both parts are set to +/-2000 dps and +/-8 g.
constexpr float kGyroLsbPerDps = 16.4f;
constexpr float kAccelLsbPerG = 4096.0f;
constexpr float kGyroScale = attcore::kPi / 180.0f / kGyroLsbPerDps;
constexpr float kAccelScale = attcore::kGravity / kAccelLsbPerG;

inline int16_t be16(const uint8_t* p) {
  return static_cast<int16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

// RM-MPU-6000A rev 4.2
namespace mpu {
constexpr uint8_t SMPLRT_DIV = 0x19;
constexpr uint8_t CONFIG = 0x1A;
constexpr uint8_t GYRO_CONFIG = 0x1B;
constexpr uint8_t ACCEL_CONFIG = 0x1C;
constexpr uint8_t ACCEL_XOUT_H = 0x3B;  // ax ay az temp gx gy gz, 14 bytes, big-endian
constexpr uint8_t PWR_MGMT_1 = 0x6B;
constexpr uint8_t WHO_AM_I = 0x75;
constexpr uint8_t WHO_AM_I_VAL = 0x68;
}  // namespace mpu

// DS-000347, user bank 0
namespace icm {
constexpr uint8_t DEVICE_CONFIG = 0x11;  // bit0 SOFT_RESET_CONFIG
constexpr uint8_t TEMP_DATA1 = 0x1D;     // temp accel(xyz) gyro(xyz), 14 bytes, big-endian
constexpr uint8_t PWR_MGMT0 = 0x4E;
constexpr uint8_t GYRO_CONFIG0 = 0x4F;   // [7:5] FS_SEL, [3:0] ODR
constexpr uint8_t ACCEL_CONFIG0 = 0x50;  // [7:5] FS_SEL, [3:0] ODR
constexpr uint8_t WHO_AM_I = 0x75;
constexpr uint8_t REG_BANK_SEL = 0x76;
constexpr uint8_t WHO_AM_I_VAL = 0x47;
constexpr uint8_t ODR_1KHZ = 0x06;
constexpr uint8_t GYRO_FS_2000DPS = 0u << 5;
constexpr uint8_t ACCEL_FS_8G = 1u << 5;
constexpr uint8_t PWR_GYRO_ACCEL_LN = 0x0F;  // gyro LN + accel LN
}  // namespace icm

#define RETURN_ON_ERR(x)              \
  do {                                \
    const esp_err_t err_ = (x);       \
    if (err_ != ESP_OK) return err_;  \
  } while (0)

}  // namespace

esp_err_t I2cBus::init(int sda, int scl) {
  i2c_master_bus_config_t cfg = {};
  cfg.i2c_port = I2C_NUM_0;
  cfg.sda_io_num = static_cast<gpio_num_t>(sda);
  cfg.scl_io_num = static_cast<gpio_num_t>(scl);
  cfg.clk_source = I2C_CLK_SRC_DEFAULT;
  cfg.glitch_ignore_cnt = 7;
  cfg.flags.enable_internal_pullup = true;  // too weak for 400 kHz, fit 2.2-4.7k externals
  return i2c_new_master_bus(&cfg, &bus_);
}

esp_err_t I2cDevice::init(I2cBus& bus, uint8_t addr, uint32_t hz) {
  i2c_device_config_t cfg = {};
  cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  cfg.device_address = addr;
  cfg.scl_speed_hz = hz;
  return i2c_master_bus_add_device(bus.handle(), &cfg, &dev_);
}

esp_err_t I2cDevice::write_reg(uint8_t reg, uint8_t value) {
  const uint8_t buf[2] = {reg, value};
  return i2c_master_transmit(dev_, buf, sizeof buf, kXferTimeoutMs * 10);
}

esp_err_t I2cDevice::read_regs(uint8_t reg, uint8_t* buf, size_t len) {
  return i2c_master_transmit_receive(dev_, &reg, 1, buf, len, kXferTimeoutMs);
}

esp_err_t Mpu6050::init(I2cBus& bus, uint8_t addr, uint32_t hz) {
  RETURN_ON_ERR(dev_.init(bus, addr, hz));
  uint8_t who = 0;
  RETURN_ON_ERR(dev_.read_reg(mpu::WHO_AM_I, who));
  if (who != mpu::WHO_AM_I_VAL) {
    ESP_LOGE(TAG, "MPU-6050 WHO_AM_I=0x%02x (expected 0x%02x)", who, mpu::WHO_AM_I_VAL);
    return ESP_ERR_NOT_FOUND;
  }
  RETURN_ON_ERR(dev_.write_reg(mpu::PWR_MGMT_1, 0x80));  // DEVICE_RESET
  vTaskDelay(pdMS_TO_TICKS(100));
  RETURN_ON_ERR(dev_.write_reg(mpu::PWR_MGMT_1, 0x01));  // wake, clock from the gyro X PLL
  vTaskDelay(pdMS_TO_TICKS(10));
  RETURN_ON_ERR(dev_.write_reg(mpu::CONFIG, 0x02));      // DLPF_CFG=2: 94/98 Hz, Fs 1 kHz
  RETURN_ON_ERR(dev_.write_reg(mpu::SMPLRT_DIV, 0x00));
  RETURN_ON_ERR(dev_.write_reg(mpu::GYRO_CONFIG, 0x18)); // FS_SEL=3: +/-2000 dps
  RETURN_ON_ERR(dev_.write_reg(mpu::ACCEL_CONFIG, 0x10));// AFS_SEL=2: +/-8 g
  ESP_LOGI(TAG, "MPU-6050 at 0x%02x ready", addr);
  return ESP_OK;
}

esp_err_t Mpu6050::read(ImuReading& out) {
  uint8_t b[14];
  RETURN_ON_ERR(dev_.read_regs(mpu::ACCEL_XOUT_H, b, sizeof b));
  out.accel = {be16(b + 0) * kAccelScale, be16(b + 2) * kAccelScale, be16(b + 4) * kAccelScale};
  out.temp_c = be16(b + 6) / 340.0f + 36.53f;
  out.gyro = {be16(b + 8) * kGyroScale, be16(b + 10) * kGyroScale, be16(b + 12) * kGyroScale};
  return ESP_OK;
}

esp_err_t Icm42688::init(I2cBus& bus, uint8_t addr, uint32_t hz) {
  RETURN_ON_ERR(dev_.init(bus, addr, hz));
  RETURN_ON_ERR(dev_.write_reg(icm::REG_BANK_SEL, 0));
  uint8_t who = 0;
  RETURN_ON_ERR(dev_.read_reg(icm::WHO_AM_I, who));
  if (who != icm::WHO_AM_I_VAL) {
    ESP_LOGE(TAG, "ICM-42688 WHO_AM_I=0x%02x (expected 0x%02x)", who, icm::WHO_AM_I_VAL);
    return ESP_ERR_NOT_FOUND;
  }
  RETURN_ON_ERR(dev_.write_reg(icm::DEVICE_CONFIG, 0x01));  // soft reset
  vTaskDelay(pdMS_TO_TICKS(5));                              // datasheet wants >= 1 ms
  RETURN_ON_ERR(dev_.write_reg(icm::REG_BANK_SEL, 0));
  RETURN_ON_ERR(dev_.write_reg(icm::GYRO_CONFIG0, icm::GYRO_FS_2000DPS | icm::ODR_1KHZ));
  RETURN_ON_ERR(dev_.write_reg(icm::ACCEL_CONFIG0, icm::ACCEL_FS_8G | icm::ODR_1KHZ));
  RETURN_ON_ERR(dev_.write_reg(icm::PWR_MGMT0, icm::PWR_GYRO_ACCEL_LN));
  vTaskDelay(pdMS_TO_TICKS(50));  // gyro start-up (~30 ms) before first valid data
  ESP_LOGI(TAG, "ICM-42688-P at 0x%02x ready", addr);
  return ESP_OK;
}

esp_err_t Icm42688::read(ImuReading& out) {
  uint8_t b[14];
  RETURN_ON_ERR(dev_.read_regs(icm::TEMP_DATA1, b, sizeof b));
  out.temp_c = be16(b + 0) / 132.48f + 25.0f;
  out.accel = {be16(b + 2) * kAccelScale, be16(b + 4) * kAccelScale, be16(b + 6) * kAccelScale};
  out.gyro = {be16(b + 8) * kGyroScale, be16(b + 10) * kGyroScale, be16(b + 12) * kGyroScale};
  return ESP_OK;
}

attcore::Vec3 sensor_to_body(const attcore::Vec3& v, int yaw_deg) {
  // FLU -> FRD
  const attcore::Vec3 b{v.x, -v.y, -v.z};
  switch (((yaw_deg % 360) + 360) % 360) {
    case 90:
      return {-b.y, b.x, b.z};
    case 180:
      return {-b.x, -b.y, b.z};
    case 270:
      return {b.y, -b.x, b.z};
    default:
      return b;
  }
}

}  // namespace app
