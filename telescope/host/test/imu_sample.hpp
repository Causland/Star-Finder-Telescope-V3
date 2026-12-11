/// @file
/// IMU samples at a chosen tube elevation, for tests.

#pragma once

#include "core/hw/imu_sensor.hpp"

#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>

namespace test
{

/// A sample at rest, with no magnetometer reading.
///
/// @param[in] tubeElevationDeg the tube's elevation, in degrees.
/// @param[in] atUs the sample's time, in µs.
///
/// @return the sample.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): test helper; units are in the names.
inline core::ImuSample_t imuSampleAt(double tubeElevationDeg, uint64_t atUs)
{
  const double rad{tubeElevationDeg * std::numbers::pi / 180.0};
  return {.accelG = {.x = std::sin(rad), .y = 0.0, .z = std::cos(rad)},
          .magUT = std::nullopt,
          .atUs = atUs};
}

} // namespace test
