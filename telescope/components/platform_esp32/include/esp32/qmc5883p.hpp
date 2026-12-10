/// @file
/// QMC5883P three-axis magnetometer over I2C.

#pragma once

#include "core/vec3.hpp"

#include <driver/i2c_master.h>
#include <esp_err.h>

#include <cstdint>
#include <optional>

namespace esp32
{

/// The QMC5883P's 7-bit I2C address.
inline constexpr uint16_t QMC5883P_ADDRESS{0x2C};

/// Reads a QMC5883P magnetometer: continuous mode, 50 Hz, ±8 G range.
class Qmc5883p
{
public:
  /// Describe the sensor; nothing is configured until `init`.
  ///
  /// @param[in] bus the I2C master bus the sensor is on.
  explicit Qmc5883p(i2c_master_bus_handle_t bus);

  Qmc5883p(const Qmc5883p&) = delete;
  Qmc5883p& operator=(const Qmc5883p&) = delete;
  Qmc5883p(Qmc5883p&&) = delete;
  Qmc5883p& operator=(Qmc5883p&&) = delete;
  ~Qmc5883p() = default;

  /// Probe the bus for the sensor, add it, check its chip ID, reset it, and start
  /// continuous measurement. Call once at startup.
  ///
  /// @return `ESP_OK`; `ESP_ERR_NOT_FOUND` if nothing answers at `QMC5883P_ADDRESS`;
  ///         `ESP_ERR_INVALID_RESPONSE` if the chip ID is wrong; or another I2C driver error.
  [[nodiscard]] esp_err_t init();

  /// Read the latest completed sample. Does not wait for a new conversion, so a read faster
  /// than 50 Hz may repeat the previous sample.
  ///
  /// @return the field, in µT; none before `init` succeeds, on an I2C error (the bus is
  ///         then reset), when the sensor reports overflow, or when the sensor has lost
  ///         its configuration (it is then reconfigured, blocking for ≈ 20 ms, and later
  ///         reads resume).
  [[nodiscard]] std::optional<core::Vec3_t> read();

private:
  i2c_master_bus_handle_t m_bus;      ///< The bus the sensor is on.
  i2c_master_dev_handle_t m_device{}; ///< The sensor, once `init` succeeds.
};

} // namespace esp32
