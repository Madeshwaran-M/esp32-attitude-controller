// SPDX-License-Identifier: MIT
// Estimator, controller, mixer and safety behind one step() call.
//
// The caller owns timing and passes timestamps in. Nothing in here reads a
// clock or allocates, which is what lets the same object run in the FreeRTOS
// task, the host sim and the unit tests.
#pragma once

#include <array>
#include <cstdint>

#include "attitude_core/attitude_controller.hpp"
#include "attitude_core/estimator.hpp"
#include "attitude_core/filters.hpp"
#include "attitude_core/gyro_calibrator.hpp"
#include "attitude_core/mixer.hpp"
#include "attitude_core/safety.hpp"

namespace attcore {

enum class EstimatorType : uint8_t { kMahony = 0, kComplementary = 1 };

struct FlightCoreConfig {
  EstimatorType estimator{EstimatorType::kMahony};
  MahonyParams mahony{};
  ComplementaryParams complementary{};
  AttitudeControllerConfig control{};
  SafetyConfig safety{};
  float loop_hz{1000.0f};
  float gyro_lpf_hz{0.0f};       ///< 2nd-order gyro LPF, 0 = off
  float motor_idle{0.06f};       ///< armed idle, keeps props turning
  float max_tilt_cmd_rad{0.6109f};  ///< 35 deg pilot angle limit
  float ground_throttle{0.05f};  ///< below this: integrators held, yaw sp tracks heading
  uint32_t gyro_cal_samples{1000};
};

struct ImuSample {
  Vec3 gyro{};    ///< rad/s, body FRD
  Vec3 accel{};   ///< m/s^2, body FRD
  uint64_t t_us{0};
};

struct PilotCommand {
  float roll{0.0f};      ///< rad
  float pitch{0.0f};     ///< rad
  float yaw_rate{0.0f};  ///< rad/s
  float throttle{0.0f};  ///< 0..1
  bool arm{false};       ///< switch level, not an edge
  uint64_t t_us{0};      ///< when the last command arrived, 0 = never
};

struct CoreOutput {
  std::array<float, kNumMotors> motor{};  ///< 0..1 with idle applied, 0 when not armed
  ArmState state{ArmState::kDisarmed};
  uint8_t failsafe{0};
  uint8_t arm_reject{0};
  MixerSaturation sat{};
  Quat q{};
  Quat q_sp{};
  Vec3 gyro{};       ///< after calibration and LPF
  Vec3 rate_sp{};
  Vec3 torque{};
  float dt{0.0f};
  bool ran_control{false};
};

class FlightCore {
 public:
  explicit FlightCore(const FlightCoreConfig& cfg = {});

  void configure(const FlightCoreConfig& cfg);
  const FlightCoreConfig& config() const { return cfg_; }

  /// Pass imu = nullptr when there is no new sample. The failsafes still run
  /// against now_us, which is how an IMU dropout gets caught.
  CoreOutput step(const ImuSample* imu, const PilotCommand& cmd, bool kill_switch,
                  uint64_t now_us);

  const AttitudeEstimator& estimator() const { return *est_; }
  const GyroCalibrator& gyro_cal() const { return cal_; }
  const Safety& safety() const { return safety_; }
  bool ready() const { return ready_; }

 private:
  void reset_control();

  FlightCoreConfig cfg_;
  MahonyFilter mahony_;
  ComplementaryFilter comp_;
  AttitudeEstimator* est_{&mahony_};
  GyroCalibrator cal_;
  std::array<BiquadLowPass, 3> gyro_lpf_{};
  AttitudeController ctrl_;
  QuadXMixer mixer_;
  Safety safety_;

  bool have_imu_{false};
  bool ready_{false};
  uint64_t last_imu_us_{0};
  float yaw_sp_{0.0f};
  Vec3 gyro_f_{};
  CoreOutput out_{};
};

}  // namespace attcore
