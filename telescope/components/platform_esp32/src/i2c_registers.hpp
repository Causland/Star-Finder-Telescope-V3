/// @file
/// Register access shared by the I2C sensors.

#pragma once

#include <driver/i2c_master.h>
#include <esp_check.h>
#include <esp_err.h>

#include <array>
#include <cstddef>
#include <cstdint>

namespace esp32
{

/// Probe the bus for a sensor and add it at 400 kHz.
///
/// @param[in] bus the bus.
/// @param[in] address the sensor's 7-bit address.
/// @param[in] tag the driver's log tag.
/// @param[out] device the sensor, once added.
/// @return `ESP_OK`; `ESP_ERR_NOT_FOUND` if nothing answers; or another I2C driver error.
inline esp_err_t addSensor(i2c_master_bus_handle_t bus, uint16_t address, const char* tag,
                           i2c_master_dev_handle_t& device)
{
  constexpr int PROBE_TIMEOUT_MS{50};
  ESP_RETURN_ON_ERROR(i2c_master_probe(bus, address, PROBE_TIMEOUT_MS), tag, "probe");
  i2c_device_config_t config{};
  config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  config.device_address = address;
  config.scl_speed_hz = 400'000;
  ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus, &config, &device), tag, "add device");
  return ESP_OK;
}

/// Timeout for each register transfer, in ms.
inline constexpr int I2C_TIMEOUT_MS{5};

/// Write one register.
///
/// @param[in] device the sensor.
/// @param[in] reg the register address.
/// @param[in] value the value to write.
/// @return `ESP_OK`, or the I2C driver's error.
inline esp_err_t writeRegister(i2c_master_dev_handle_t device, uint8_t reg, uint8_t value)
{
  const std::array<uint8_t, 2> bytes{reg, value};
  return i2c_master_transmit(device, bytes.data(), bytes.size(), I2C_TIMEOUT_MS);
}

/// Read consecutive registers.
///
/// @param[in] device the sensor.
/// @param[in] reg the first register address.
/// @param[out] data where the values go; its size is the number of registers read.
/// @return `ESP_OK`, or the I2C driver's error.
template <std::size_t N>
esp_err_t readRegisters(i2c_master_dev_handle_t device, uint8_t reg, std::array<uint8_t, N>& data)
{
  return i2c_master_transmit_receive(device, &reg, 1, data.data(), data.size(), I2C_TIMEOUT_MS);
}

/// Join a reading's two bytes.
///
/// @param[in] high the high byte.
/// @param[in] low the low byte.
/// @return the signed count.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): the names say which.
constexpr int16_t toCount(uint8_t high, uint8_t low)
{
  return static_cast<int16_t>(static_cast<uint16_t>(low) |
                              static_cast<uint16_t>(static_cast<uint16_t>(high) << 8U));
}

} // namespace esp32
