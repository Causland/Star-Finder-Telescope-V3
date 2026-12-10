/// @file
/// QMC5883P magnetometer over the ESP-IDF I2C master driver.

#include "esp32/qmc5883p.hpp"

#include <esp_check.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <array>
#include <cstddef>
#include <cstdint>

namespace esp32
{

namespace
{

/// Log tag for this driver.
constexpr const char* TAG{"qmc5883p"};

/// Bus clock for the sensor, in Hz.
constexpr uint32_t SCL_SPEED_HZ{400'000};

/// Timeout for the startup probe, in ms.
constexpr int PROBE_TIMEOUT_MS{50};

/// Timeout for each register transfer, in ms.
constexpr int I2C_TIMEOUT_MS{5};

constexpr uint8_t REG_CHIP_ID{0x00};        ///< Chip ID.
constexpr uint8_t REG_DATA{0x01};           ///< X, Y, Z as little-endian int16.
constexpr uint8_t REG_STATUS{0x09};         ///< Bit 0: data ready; bit 1: overflow.
constexpr uint8_t REG_CONTROL_1{0x0A};      ///< Oversampling, data rate, mode.
constexpr uint8_t REG_CONTROL_2{0x0B};      ///< Soft reset, self test, range, set/reset.
constexpr uint8_t REG_AXIS_SIGN{0x29};      ///< Axis sign definition (application note).
constexpr uint8_t CHIP_ID{0x80};            ///< The QMC5883P's chip ID.
constexpr uint8_t SOFT_RESET{0x80};         ///< Control 2 value that resets the chip.
constexpr uint8_t AXIS_SIGN{0x06};          ///< The application note's axis sign value.
constexpr uint8_t STATUS_OVERFLOW{1U << 1}; ///< Status bit: a reading exceeded the range.

/// Control 2: range ±8 G (bits 3–2 = 10), set and reset on (bits 1–0 = 00).
constexpr uint8_t CONTROL_2{0x08};

/// Control 1: OSR2 8 (bits 7–6 = 11), OSR1 8 (bits 5–4 = 00), 50 Hz (bits 3–2 = 01),
/// continuous mode (bits 1–0 = 11).
constexpr uint8_t CONTROL_1{0xC7};

/// Bytes read per sample: registers 0x01 (data) through 0x0A (control 1).
constexpr std::size_t READ_LENGTH{REG_CONTROL_1 - REG_DATA + 1};

/// Offset of the status register in a sample read.
constexpr std::size_t STATUS_OFFSET{REG_STATUS - REG_DATA};

/// Offset of control 1 in a sample read.
constexpr std::size_t CONTROL_1_OFFSET{REG_CONTROL_1 - REG_DATA};

/// Counts per µT at ±8 G: 3750 LSB/G, and 1 G = 100 µT.
constexpr double COUNTS_PER_UT{37.5};

/// Delay after a soft reset before the chip accepts configuration, in ms.
constexpr uint32_t RESET_DELAY_MS{10};

/// Delay after a mode change before control 2 is written, in ms.
constexpr uint32_t MODE_DELAY_MS{20};

/// Configuration attempts before `init` gives up.
constexpr int CONFIGURE_ATTEMPTS{3};

/// Write one register.
///
/// @param[in] device the sensor.
/// @param[in] reg the register address.
/// @param[in] value the value to write.
/// @return `ESP_OK`, or the I2C driver's error.
esp_err_t writeRegister(i2c_master_dev_handle_t device, uint8_t reg, uint8_t value)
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

/// Write the configuration once, then read it back.
///
/// @param[in] device the sensor.
/// @return `ESP_OK` if control 1, control 2 and the axis sign read back as written;
///         `ESP_ERR_INVALID_STATE` if any differs; or the I2C driver's error.
// NOLINTBEGIN(misc-const-correctness): ESP_RETURN_ON_ERROR declares a non-const local.
esp_err_t configure(i2c_master_dev_handle_t device)
{
  ESP_RETURN_ON_ERROR(writeRegister(device, REG_CONTROL_1, CONTROL_1), TAG, "control 1");
  vTaskDelay(pdMS_TO_TICKS(MODE_DELAY_MS));
  ESP_RETURN_ON_ERROR(writeRegister(device, REG_CONTROL_2, CONTROL_2), TAG, "control 2");
  ESP_RETURN_ON_ERROR(writeRegister(device, REG_AXIS_SIGN, AXIS_SIGN), TAG, "axis sign");
  std::array<uint8_t, 1> control1{};
  std::array<uint8_t, 1> control2{};
  std::array<uint8_t, 1> axisSign{};
  ESP_RETURN_ON_ERROR(readRegisters(device, REG_CONTROL_1, control1), TAG, "read control 1");
  ESP_RETURN_ON_ERROR(readRegisters(device, REG_CONTROL_2, control2), TAG, "read control 2");
  ESP_RETURN_ON_ERROR(readRegisters(device, REG_AXIS_SIGN, axisSign), TAG, "read axis sign");
  return control1[0] == CONTROL_1 && control2[0] == CONTROL_2 && axisSign[0] == AXIS_SIGN
             ? ESP_OK
             : ESP_ERR_INVALID_STATE;
}
// NOLINTEND(misc-const-correctness)

/// Decode a little-endian int16 field to µT.
///
/// @param[in] low the low byte.
/// @param[in] high the high byte.
/// @return the field, in µT.
double toUt(uint8_t low, uint8_t high)
{
  const auto raw{static_cast<int16_t>(static_cast<uint16_t>(low) |
                                      static_cast<uint16_t>(static_cast<uint16_t>(high) << 8U))};
  return static_cast<double>(raw) / COUNTS_PER_UT;
}

} // namespace

Qmc5883p::Qmc5883p(i2c_master_bus_handle_t bus) : m_bus{bus} {}

// NOLINTBEGIN(misc-const-correctness): ESP_RETURN_ON_ERROR declares a non-const local.
esp_err_t Qmc5883p::init()
{
  ESP_RETURN_ON_ERROR(i2c_master_probe(m_bus, QMC5883P_ADDRESS, PROBE_TIMEOUT_MS), TAG, "probe");

  i2c_device_config_t config{};
  config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
  config.device_address = QMC5883P_ADDRESS;
  config.scl_speed_hz = SCL_SPEED_HZ;
  i2c_master_dev_handle_t device{};
  ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(m_bus, &config, &device), TAG, "add device");

  std::array<uint8_t, 1> chipId{};
  ESP_RETURN_ON_ERROR(readRegisters(device, REG_CHIP_ID, chipId), TAG, "read chip ID");
  ESP_RETURN_ON_FALSE(chipId[0] == CHIP_ID, ESP_ERR_INVALID_RESPONSE, TAG, "chip ID 0x%02X",
                      chipId[0]);
  ESP_RETURN_ON_ERROR(writeRegister(device, REG_CONTROL_2, SOFT_RESET), TAG, "soft reset");
  vTaskDelay(pdMS_TO_TICKS(RESET_DELAY_MS));
  // After a reset the first control 2 write is lost and clears the other registers, so
  // configure until the registers read back as written.
  esp_err_t err{ESP_ERR_INVALID_STATE};
  for (int attempt{}; attempt < CONFIGURE_ATTEMPTS && err == ESP_ERR_INVALID_STATE; ++attempt)
  {
    err = configure(device);
  }
  ESP_RETURN_ON_ERROR(err, TAG, "configure");
  m_device = device;
  return ESP_OK;
}
// NOLINTEND(misc-const-correctness)

std::optional<core::Vec3_t> Qmc5883p::read()
{
  if (m_device == nullptr)
  {
    return std::nullopt;
  }
  // One transfer, so the status and control 1 describe the same sample as the data.
  std::array<uint8_t, READ_LENGTH> regs{};
  if (readRegisters(m_device, REG_DATA, regs) != ESP_OK)
  {
    (void)i2c_master_bus_reset(m_bus);
    return std::nullopt;
  }
  if (regs[CONTROL_1_OFFSET] != CONTROL_1)
  {
    // The chip lost its configuration (a power dip or reset): its data is not a reading.
    (void)configure(m_device);
    return std::nullopt;
  }
  if ((regs[STATUS_OFFSET] & STATUS_OVERFLOW) != 0)
  {
    return std::nullopt;
  }
  return core::Vec3_t{
      .x = toUt(regs[0], regs[1]), .y = toUt(regs[2], regs[3]), .z = toUt(regs[4], regs[5])};
}

} // namespace esp32
