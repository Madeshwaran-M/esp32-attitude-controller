// SPDX-License-Identifier: MIT
// MPU-6050 and ICM-42688-P over I2C, straight from the register maps, on the
// IDF v5 i2c_master driver.
#pragma once

#include <cstdint>

#include "attitude_core/vec3.hpp"
#include "driver/i2c_master.h"
#include "esp_err.h"

namespace app {

/// Sensor axes, not body: X fwd, Y left, Z up for a face-up breakout.
struct ImuReading {
  attcore::Vec3 gyro;   ///< rad/s
  attcore::Vec3 accel;  ///< m/s^2, +g on Z when flat
  float temp_c{0.0f};
};

class I2cBus {
 public:
  esp_err_t init(int sda, int scl);
  i2c_master_bus_handle_t handle() const { return bus_; }

 private:
  i2c_master_bus_handle_t bus_{nullptr};
};

class I2cDevice {
 public:
  esp_err_t init(I2cBus& bus, uint8_t addr, uint32_t hz);
  esp_err_t write_reg(uint8_t reg, uint8_t value);
  esp_err_t read_regs(uint8_t reg, uint8_t* buf, size_t len);
  esp_err_t read_reg(uint8_t reg, uint8_t& value) { return read_regs(reg, &value, 1); }

 private:
  i2c_master_dev_handle_t dev_{nullptr};
};

class ImuDriver {
 public:
  virtual ~ImuDriver() = default;
  virtual esp_err_t init(I2cBus& bus, uint8_t addr, uint32_t hz) = 0;
  /// One 14-byte burst read.
  virtual esp_err_t read(ImuReading& out) = 0;
  virtual const char* name() const = 0;
};

/// MPU-6050: +/-2000 dps (16.4 LSB/dps), +/-8 g (4096 LSB/g), DLPF 98 Hz, 1 kHz.
class Mpu6050 final : public ImuDriver {
 public:
  esp_err_t init(I2cBus& bus, uint8_t addr, uint32_t hz) override;
  esp_err_t read(ImuReading& out) override;
  const char* name() const override { return "MPU-6050"; }

 private:
  I2cDevice dev_;
};

/// ICM-42688-P: +/-2000 dps, +/-8 g, ODR 1 kHz, low-noise mode, bank 0 only.
class Icm42688 final : public ImuDriver {
 public:
  esp_err_t init(I2cBus& bus, uint8_t addr, uint32_t hz) override;
  esp_err_t read(ImuReading& out) override;
  const char* name() const override { return "ICM-42688-P"; }

 private:
  I2cDevice dev_;
};

/// Sensor axes -> body FRD, then the board yaw rotation.
attcore::Vec3 sensor_to_body(const attcore::Vec3& v, int yaw_deg);

}  // namespace app
