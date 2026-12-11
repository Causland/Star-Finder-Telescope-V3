/// @file
/// The IMU reader task and the sensors' configured mounting.

#include "esp32/imu_reader.hpp"

#include "core/vec3.hpp"

#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/task.h>
#include <sdkconfig.h>

#include <cstdint>
#include <cstdlib>

namespace esp32
{

namespace
{

/// Log tag for the IMU.
constexpr const char* TAG{"imu"};

/// Read period: 50 Hz, the sensors' own rate.
constexpr TickType_t READ_PERIOD{pdMS_TO_TICKS(20)};

constexpr BaseType_t READER_CORE{0};      ///< Reader task's core, away from the control task.
constexpr UBaseType_t READER_PRIORITY{3}; ///< Reader task's priority, below the network task.
constexpr uint32_t READER_STACK{4096};    ///< Reader task's stack, in bytes.

/// Parse one sensor's axis map, or log the option and abort.
///
/// @param[in] option the Kconfig option's name, for the log.
/// @param[in] value its value.
///
/// @return the map.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): local to this file; a name and its value.
core::AxisMap_t axisMapOrAbort(const char* option, const char* value)
{
  const std::optional<core::AxisMap_t> map{core::parseAxisMap(value)};
  if (!map)
  {
    ESP_LOGE(TAG, "bad %s \"%s\"", option, value);
    std::abort();
  }
  return *map;
}

} // namespace

ImuMounting_t imuMountingFromConfig()
{
  return {.accel =
              axisMapOrAbort("CONFIG_TELESCOPE_IMU_ACCEL_AXES", CONFIG_TELESCOPE_IMU_ACCEL_AXES),
          .mag = axisMapOrAbort("CONFIG_TELESCOPE_IMU_MAG_AXES", CONFIG_TELESCOPE_IMU_MAG_AXES)};
}

ImuReader::ImuReader(Mpu6050& accel, Qmc5883p& mag, const ImuMounting_t& mounting)
    : m_accel{accel}, m_mag{mag}, m_mounting{mounting}
{
}

void ImuReader::start()
{
  if (xTaskCreatePinnedToCore(&ImuReader::task, "imu", READER_STACK, this, READER_PRIORITY, nullptr,
                              READER_CORE) != pdPASS)
  {
    ESP_LOGE(TAG, "cannot create the reader task");
    std::abort();
  }
}

std::optional<core::ImuSample_t> ImuReader::read()
{
  portENTER_CRITICAL(&m_lock);
  const std::optional<core::ImuSample_t> latest{m_latest};
  portEXIT_CRITICAL(&m_lock);
  return latest;
}

void ImuReader::task(void* context)
{
  static_cast<ImuReader*>(context)->run();
}

void ImuReader::run()
{
  TickType_t wake{xTaskGetTickCount()};
  for (;;)
  {
    if (const std::optional<core::ImuSample_t> latest{sample()})
    {
      portENTER_CRITICAL(&m_lock);
      m_latest = latest;
      portEXIT_CRITICAL(&m_lock);
    }
    vTaskDelayUntil(&wake, READ_PERIOD);
  }
}

/// @details
/// The time is taken right after the accelerometer read: the magnetometer's can block while it
/// reconfigures, and staleness is judged on the accelerometer.
std::optional<core::ImuSample_t> ImuReader::sample()
{
  const std::optional<core::Vec3_t> accel{m_accel.read()};
  if (!accel)
  {
    return std::nullopt;
  }
  const auto atUs{static_cast<uint64_t>(esp_timer_get_time())};
  const std::optional<core::Vec3_t> mag{m_mag.read()};
  return core::ImuSample_t{.accelG = core::toTube(m_mounting.accel, *accel),
                           .magUT = mag ? std::optional{core::toTube(m_mounting.mag, *mag)}
                                        : std::nullopt,
                           .atUs = atUs};
}

} // namespace esp32
