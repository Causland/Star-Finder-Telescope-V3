/// @file
/// MPU-6050 accelerometer over the ESP-IDF I2C master driver.

#include "esp32/mpu6050.hpp"

#include "i2c_registers.hpp"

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
constexpr const char* TAG{"mpu6050"};

constexpr uint8_t REG_DATA{0x3B};       ///< Acceleration X, Y, Z as big-endian int16.
constexpr uint8_t REG_PWR_MGMT_1{0x6B}; ///< Reset, sleep, clock source.
constexpr uint8_t REG_WHO_AM_I{0x75};   ///< Chip ID.
constexpr uint8_t CHIP_ID{0x68};        ///< The MPU-6050's chip ID.
constexpr uint8_t DEVICE_RESET{0x80};   ///< Power management 1 value that resets the chip.

/// Power management 1 while running: awake, internal oscillator. After a power loss it reads
/// 0x40 (asleep).
constexpr uint8_t PWR_MGMT_1{0x00};

/// A register and the value it must hold.
struct RegisterValue_t
{
  uint8_t reg{};   ///< Register address.
  uint8_t value{}; ///< Its value.
};

/// The configuration, in the order it is written: the chip is woken first.
constexpr std::array<RegisterValue_t, 5> CONFIGURATION{{
    {.reg = REG_PWR_MGMT_1, .value = PWR_MGMT_1},
    {.reg = 0x6C, .value = 0x07}, // Power management 2: gyroscopes in standby.
    {.reg = 0x19, .value = 19},   // Sample rate divider: 1 kHz / (1 + 19) = 50 Hz.
    {.reg = 0x1A, .value = 0x04}, // Config: accelerometer low-pass at 21 Hz.
    {.reg = 0x1C, .value = 0x00}, // Accelerometer config: ±2 g.
}};

/// Counts per g at ±2 g.
constexpr double COUNTS_PER_G{16384.0};

/// Delay after a reset before the chip accepts configuration, in ms.
constexpr uint32_t RESET_DELAY_MS{100};

/// Configuration attempts before `init` gives up.
constexpr int CONFIGURE_ATTEMPTS{3};

/// Write the configuration once, then read it back.
///
/// @param[in] device the sensor.
/// @return `ESP_OK` if every register reads back as written; `ESP_ERR_INVALID_STATE` if any
///         differs; or the I2C driver's error.
esp_err_t configure(i2c_master_dev_handle_t device)
{
  for (const RegisterValue_t& setting : CONFIGURATION)
  {
    ESP_RETURN_ON_ERROR(writeRegister(device, setting.reg, setting.value), TAG,
                        "write register 0x%02X", setting.reg);
  }
  for (const RegisterValue_t& setting : CONFIGURATION)
  {
    std::array<uint8_t, 1> value{};
    ESP_RETURN_ON_ERROR(readRegisters(device, setting.reg, value), TAG, "read register 0x%02X",
                        setting.reg);
    if (value[0] != setting.value)
    {
      return ESP_ERR_INVALID_STATE;
    }
  }
  return ESP_OK;
}

/// Decode a big-endian int16 acceleration to g.
///
/// @param[in] high the high byte.
/// @param[in] low the low byte.
/// @return the acceleration, in g.
double toG(uint8_t high, uint8_t low)
{
  return static_cast<double>(toCount(high, low)) / COUNTS_PER_G;
}

} // namespace

Mpu6050::Mpu6050(i2c_master_bus_handle_t bus) : m_bus{bus} {}

esp_err_t Mpu6050::init()
{
  i2c_master_dev_handle_t device{};
  if (const esp_err_t err{addSensor(m_bus, MPU6050_ADDRESS, TAG, device)}; err != ESP_OK)
  {
    return err;
  }
  std::array<uint8_t, 1> chipId{};
  ESP_RETURN_ON_ERROR(readRegisters(device, REG_WHO_AM_I, chipId), TAG, "read chip ID");
  ESP_RETURN_ON_FALSE(chipId[0] == CHIP_ID, ESP_ERR_INVALID_RESPONSE, TAG,
                      "WHO_AM_I 0x%02X, expected 0x%02X", chipId[0], CHIP_ID);
  ESP_RETURN_ON_ERROR(writeRegister(device, REG_PWR_MGMT_1, DEVICE_RESET), TAG, "reset");
  vTaskDelay(pdMS_TO_TICKS(RESET_DELAY_MS));
  esp_err_t err{ESP_ERR_INVALID_STATE};
  for (int attempt{}; attempt < CONFIGURE_ATTEMPTS && err == ESP_ERR_INVALID_STATE; ++attempt)
  {
    err = configure(device);
  }
  ESP_RETURN_ON_ERROR(err, TAG, "configure");
  m_device = device;
  m_configured = true;
  return ESP_OK;
}

/// @details
/// Power management 1 is read after the data, so a power loss before or during the data read
/// is seen in the same call. A reconfiguration that fails part way can leave the chip awake
/// with the wrong filter, which power management 1 alone would not show, so `m_configured`
/// keeps it retrying until the whole configuration reads back.
std::optional<core::Vec3_t> Mpu6050::read()
{
  if (m_device == nullptr)
  {
    return std::nullopt;
  }
  std::array<uint8_t, 6> data{};
  std::array<uint8_t, 1> power{};
  if (readRegisters(m_device, REG_DATA, data) != ESP_OK ||
      readRegisters(m_device, REG_PWR_MGMT_1, power) != ESP_OK)
  {
    (void)i2c_master_bus_reset(m_bus);
    return std::nullopt;
  }
  if (!m_configured || power[0] != PWR_MGMT_1)
  {
    // The chip lost its configuration (a power dip or reset): its data is not a reading.
    m_configured = configure(m_device) == ESP_OK;
    return std::nullopt;
  }
  return core::Vec3_t{
      .x = toG(data[0], data[1]), .y = toG(data[2], data[3]), .z = toG(data[4], data[5])};
}

} // namespace esp32
