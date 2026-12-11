/// @file
/// Hardware interface for the tube's accelerometer and magnetometer.

#pragma once

#include "core/vec3.hpp"

#include <cstdint>
#include <optional>

namespace core
{

/// One accelerometer reading, with a magnetometer reading when there is one.
///
/// Both vectors are in the tube frame: x along the tube toward its sky end, y along the
/// elevation axis, z completing the frame.
struct ImuSample_t
{
  Vec3_t accelG;               ///< Acceleration, in g; at rest, +1 g pointing up.
  std::optional<Vec3_t> magUT; ///< Magnetic field, in µT; none if only that sensor failed.
  uint64_t atUs{};             ///< Telescope clock time of the accelerometer reading, in µs.
};

/// Latest accelerometer and magnetometer sample, in the tube frame.
///
/// Implementations apply the sensors' mounting and report; judging the sample (stale, far
/// from 1 g) belongs to the IMU component.
class ImuSensor
{
public:
  ImuSensor() = default;
  ImuSensor(const ImuSensor&) = delete;
  ImuSensor& operator=(const ImuSensor&) = delete;
  ImuSensor(ImuSensor&&) = delete;
  ImuSensor& operator=(ImuSensor&&) = delete;

  /// Get the most recent sample. Must not block: the control tick calls it.
  ///
  /// @return the newest sample, or `std::nullopt` if there is none yet. The same sample is
  ///         returned until a newer one is read.
  [[nodiscard]] virtual std::optional<ImuSample_t> read() = 0;

protected:
  ~ImuSensor() = default;
};

} // namespace core
