/// @file
/// Tube elevation from gravity: 1 g gate, exponential low-pass, and staleness.

#include "core/imu/imu.hpp"

#include "core/hw/imu_sensor.hpp"
#include "core/vec3.hpp"

#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>

namespace core
{
namespace
{
/// Elevation of the tube's sky end above the horizon.
///
/// @param[in] accelG the acceleration at rest, in the tube frame.
///
/// @return the elevation, in degrees, −90 to 90.
double elevationDeg(const Vec3_t& accelG)
{
  return std::atan2(accelG.x, std::hypot(accelG.y, accelG.z)) * 180.0 / std::numbers::pi;
}
} // namespace

Imu::Imu(const ImuConfig_t& config) : m_config{config} {}

void Imu::apply(const ImuConfig_t& config)
{
  m_config = config;
}

/// @details
/// The tick runs faster than the sensor, so the same sample arrives more than once; its
/// `atUs` tells, and the filter steps once per sample. A sample can also be slightly newer
/// than `nowUs`, which the tick read first; its age is then zero.
ImuSnapshot_t Imu::step(uint64_t nowUs, const std::optional<ImuSample_t>& sample)
{
  if (sample && (!m_lastSeenUs || sample->atUs > *m_lastSeenUs))
  {
    m_lastSeenUs = sample->atUs;
    m_snapshot.accelG = sample->accelG;
    m_snapshot.magUT = sample->magUT;
    filter(*sample);
  }
  m_snapshot.plausible = m_lastAcceptedUs && (*m_lastAcceptedUs >= nowUs ||
                                              nowUs - *m_lastAcceptedUs <= m_config.staleTimeoutUs);
  return m_snapshot;
}

void Imu::filter(const ImuSample_t& sample)
{
  const Vec3_t& a{sample.accelG};
  if (std::abs(std::hypot(a.x, a.y, a.z) - 1.0) > m_config.gravityToleranceG)
  {
    return;
  }
  const double rawDeg{elevationDeg(a)};
  if (m_lastAcceptedUs)
  {
    const double elapsed{static_cast<double>(sample.atUs - *m_lastAcceptedUs) /
                         static_cast<double>(m_config.filterTimeConstantUs)};
    m_snapshot.tubeElevationDeg +=
        (1.0 - std::exp(-elapsed)) * (rawDeg - m_snapshot.tubeElevationDeg);
  }
  else
  {
    m_snapshot.tubeElevationDeg = rawDeg;
  }
  m_lastAcceptedUs = sample.atUs;
}

} // namespace core
