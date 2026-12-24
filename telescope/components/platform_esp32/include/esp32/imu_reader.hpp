/// @file
/// Reads the tube's accelerometer and magnetometer on a background task.

#pragma once

#include "core/hw/imu_sensor.hpp"
#include "core/imu/axis_map.hpp"
#include "esp32/mpu6050.hpp"
#include "esp32/qmc5883p.hpp"

#include <freertos/FreeRTOS.h>

#include <optional>

namespace esp32
{

/// How both IMU sensors are mounted on the tube.
struct ImuMounting_t
{
  core::AxisMap_t accel; ///< Accelerometer.
  core::AxisMap_t mag;   ///< Magnetometer.
};

/// The mounting set in the build config (`CONFIG_TELESCOPE_IMU_ACCEL_AXES` and
/// `CONFIG_TELESCOPE_IMU_MAG_AXES`). Logs the option and aborts if either is malformed.
///
/// @return the mounting.
ImuMounting_t imuMountingFromConfig();

/// Reads both sensors at 50 Hz on its own task and keeps the latest sample, in the tube
/// frame. Once started, the task is the only user of the sensors. Their bus is shared with the
/// camera's sensor, whose transfers the `i2c_master` driver serializes with theirs.
class ImuReader final : public core::ImuSensor
{
public:
  /// Describe the reader; nothing is read until `start`.
  ///
  /// @param[in] accel the accelerometer; must outlive the reader.
  /// @param[in] mag the magnetometer; must outlive the reader.
  /// @param[in] mounting how both are mounted.
  ImuReader(Mpu6050& accel, Qmc5883p& mag, const ImuMounting_t& mounting);

  /// Create the reader task. Call once, after both sensors' `init`, successful or not; aborts
  /// if the task cannot be created.
  void start();

  /// Copy the latest sample; never touches the bus. Safe from any task.
  ///
  /// @return the newest sample, or `std::nullopt` until the accelerometer is first read. An
  ///         accelerometer that stops answering leaves the last sample in place.
  [[nodiscard]] std::optional<core::ImuSample_t> read() override;

private:
  /// Task entry point; forwards to `run`.
  ///
  /// @param[in] context the ImuReader that created the task.
  static void task(void* context);

  /// Read and publish once per period, forever.
  [[noreturn]] void run();

  /// Read both sensors once.
  ///
  /// @return the sample, or none when the accelerometer gave no reading.
  std::optional<core::ImuSample_t> sample();

  Mpu6050& m_accel;         ///< Accelerometer; reader task only.
  Qmc5883p& m_mag;          ///< Magnetometer; reader task only.
  ImuMounting_t m_mounting; ///< How both are mounted.

  portMUX_TYPE m_lock = portMUX_INITIALIZER_UNLOCKED; ///< Guards `m_latest`.
  std::optional<core::ImuSample_t> m_latest;          ///< Last sample read.
};

} // namespace esp32
