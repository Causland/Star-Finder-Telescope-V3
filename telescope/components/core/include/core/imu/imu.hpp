/// @file
/// The IMU component: filtered tube elevation and its plausibility, from raw samples.

#pragma once

#include "core/hw/imu_sensor.hpp"
#include "core/vec3.hpp"

#include <cstdint>
#include <optional>

namespace core
{

/// The IMU's configuration section.
struct ImuConfig_t
{
  double gravityToleranceG{};      ///< Largest accepted difference of |accel| from 1 g, in g.
  uint64_t filterTimeConstantUs{}; ///< Elevation low-pass time constant, in µs.
  uint64_t staleTimeoutUs{};       ///< Plausible for this long after an accepted sample, in µs.
};

/// The IMU's state after a step. Vectors are in the tube frame (see `ImuSample_t`).
struct ImuSnapshot_t
{
  std::optional<Vec3_t> accelG; ///< Latest raw acceleration, in g, accepted or not; or none yet.
  std::optional<Vec3_t> magUT;  ///< Field in the latest sample, in µT, or none.
  double tubeElevationDeg{};    ///< Filtered tube elevation above the horizon, in degrees.
  bool plausible{};             ///< False when `tubeElevationDeg` cannot be trusted.
};

/// Computes tube elevation from gravity and judges whether it can be trusted.
///
/// Passes the raw vectors through. Heading and tilt are computed on the ground, and how long
/// an implausible IMU is tolerated is the supervisor's decision.
class Imu
{
public:
  /// Create an IMU with no sample, not plausible.
  ///
  /// @param[in] config the IMU's configuration section.
  explicit Imu(const ImuConfig_t& config);

  /// Replace the configuration; takes effect on the next step. The filtered elevation and
  /// the sample history stay.
  ///
  /// @param[in] config the IMU's configuration section.
  void apply(const ImuConfig_t& config);

  /// Take in this tick's sample. Call once per tick.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  /// @param[in] sample the sensor's latest sample, or none; one already seen is ignored.
  ///
  /// @return the state after this step.
  ImuSnapshot_t step(uint64_t nowUs, const std::optional<ImuSample_t>& sample);

private:
  /// Move the filtered elevation toward a sample's, unless the sample is far from 1 g.
  ///
  /// @param[in] sample a sample not seen before.
  void filter(const ImuSample_t& sample);

  ImuConfig_t m_config;                     ///< The IMU's configuration section.
  ImuSnapshot_t m_snapshot;                 ///< State after the last step.
  std::optional<uint64_t> m_lastSeenUs;     ///< Time of the last new sample, in µs.
  std::optional<uint64_t> m_lastAcceptedUs; ///< Time of the last accepted sample, in µs.
};

} // namespace core
