/// @file
/// Turns an axis target into a setpoint that respects the supervisor's permit.

#pragma once

#include "core/permit.hpp"

#include <cstdint>
#include <optional>

namespace core
{

/// The shaper's part of the setpoint-sources configuration section, for one axis.
struct ShaperConfig_t
{
  /// Largest distance between the measured angle and a fixed target that still counts as
  /// settled, in axis degrees. Set it at or above the axis hold band
  /// (`AxisConfig_t::holdBandDeg`), or the axis may stop short of settling.
  double settleToleranceDeg{};
};

/// One tick of shaper output.
struct ShaperOutput_t
{
  std::optional<double> setpointDeg; ///< Shaped setpoint, in degrees, or none when idle.
  double velocityDps{};              ///< Shaped velocity, in °/s; 0 when idle.
  /// True when the shaped position is at the target and stopped, and the measured angle is
  /// within the settle tolerance of it.
  bool settled{};
};

/// Shapes one axis's target into a setpoint within the permit's caps and directions.
///
/// A trapezoidal profile: the shaped velocity never exceeds `maxRateDps`, changes by at
/// most `maxAccelDps2` per second, and slows in time to stop at a fixed target. A moving
/// target (a trajectory, a manual rate) is tracked with the same caps, using the
/// target's own velocity so tracking does not lag. A blocked direction stops the shaped
/// position at once, the only case where the acceleration cap is bypassed. It does not
/// decide the target or the permit.
class Shaper
{
public:
  /// Create an idle shaper.
  ///
  /// @param[in] config the shaper's configuration.
  explicit Shaper(const ShaperConfig_t& config);

  /// Replace the configuration; takes effect on the next shape.
  ///
  /// @param[in] config the shaper's configuration.
  void apply(const ShaperConfig_t& config);

  /// Advance the shaped setpoint to `nowUs`. Call once per tick.
  ///
  /// With no target, or an "outputs off" permit, the shaper goes idle and outputs none.
  /// Going from idle to active, it starts at `measuredDeg` with zero velocity, so leaving
  /// Hold never makes the setpoint jump.
  ///
  /// @param[in] nowUs the current telescope time, in µs; the time step is from the
  ///            previous call.
  /// @param[in] targetDeg the axis target, in degrees, or none.
  /// @param[in] permit the supervisor's permit for this axis.
  /// @param[in] measuredDeg this tick's measured axis angle, in degrees.
  ///
  /// @return the shaped setpoint, velocity, and settled flag.
  [[nodiscard]] ShaperOutput_t shape(uint64_t nowUs, std::optional<double> targetDeg,
                                     const Permit_t& permit, double measuredDeg);

private:
  /// Move the shaped position from the previous tick's time to `nowUs`, toward the target.
  ///
  /// @param[in] nowUs the current telescope time, in µs; after the previous tick's.
  /// @param[in] targetDeg the axis target, in degrees.
  /// @param[in] permit the supervisor's permit for this axis.
  void advance(uint64_t nowUs, double targetDeg, const Permit_t& permit);

  ShaperConfig_t m_config;  ///< The shaper's configuration.
  bool m_active{};          ///< False while idle.
  double m_positionDeg{};   ///< Shaped position, in degrees, while active.
  double m_velocityDps{};   ///< Shaped velocity, in °/s.
  double m_lastTargetDeg{}; ///< Previous tick's target, in degrees.
  uint64_t m_lastUs{};      ///< Time of the previous shape, in µs.
};

} // namespace core
