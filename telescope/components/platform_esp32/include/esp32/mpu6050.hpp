/// @file
/// MPU-6050 accelerometer over I2C.

#pragma once

#include "core/vec3.hpp"

#include <driver/i2c_master.h>
#include <esp_err.h>

#include <cstdint>
#include <optional>

namespace esp32
{

/// The MPU-6050's 7-bit I2C address with AD0 low or unconnected.
inline constexpr uint16_t MPU6050_ADDRESS{0x68};

/// Reads an MPU-6050's accelerometer: 50 Hz, ±2 g range, 21 Hz low-pass. Its gyroscopes are
/// in standby.
class Mpu6050
{
public:
  /// Describe the sensor; nothing is configured until `init`.
  ///
  /// @param[in] bus the I2C master bus the sensor is on.
  explicit Mpu6050(i2c_master_bus_handle_t bus);

  Mpu6050(const Mpu6050&) = delete;
  Mpu6050& operator=(const Mpu6050&) = delete;
  Mpu6050(Mpu6050&&) = delete;
  Mpu6050& operator=(Mpu6050&&) = delete;
  ~Mpu6050() = default;

  /// Probe the bus for the sensor, add it, check its ID, reset it, and configure it. Blocks
  /// for ≈ 100 ms. Call once at startup.
  ///
  /// @return `ESP_OK`; `ESP_ERR_NOT_FOUND` if nothing answers at `MPU6050_ADDRESS`;
  ///         `ESP_ERR_INVALID_RESPONSE` if the ID is wrong (the log names the ID read);
  ///         `ESP_ERR_INVALID_STATE` if the configuration does not read back; or another I2C
  ///         driver error.
  [[nodiscard]] esp_err_t init();

  /// Read the latest completed sample. Does not wait for a new conversion, so a read faster
  /// than 50 Hz may repeat the previous sample.
  ///
  /// @return the acceleration, in g, in the chip's axes; none before `init` succeeds, on an
  ///         I2C error (the bus is then reset), or when the sensor has lost its
  ///         configuration (it is then reconfigured, and later reads resume).
  [[nodiscard]] std::optional<core::Vec3_t> read();

private:
  i2c_master_bus_handle_t m_bus;      ///< The bus the sensor is on.
  i2c_master_dev_handle_t m_device{}; ///< The sensor, once `init` succeeds.
  bool m_configured{};                ///< The last configuration read back as written.
};

} // namespace esp32
