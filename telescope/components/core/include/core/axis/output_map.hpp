/// @file
/// Speed command to continuous-servo pulse width.

#pragma once

#include <cstdint>

namespace core
{

/// Pulse widths of one continuous servo.
struct OutputMapConfig_t
{
  uint32_t centerUs{};    ///< Pulse width at which the servo stands still, in µs.
  uint32_t deadbandUs{};  ///< Offset from center below which the servo does not turn, in µs.
  uint32_t maxOffsetUs{}; ///< Offset from center at full speed, in µs; never exceeded.
};

/// Map a speed command to a servo pulse width.
///
/// Zero is center. Any other command starts just past the deadband, so small commands
/// still turn the servo, and scales linearly to `maxOffsetUs` at ±1. Positive is a
/// pulse above center.
///
/// @param[in] command the speed command; clamped to [-1, 1], NaN is treated as 0.
/// @param[in] config the servo's pulse widths.
///
/// @return the pulse width, in µs, within center ± `maxOffsetUs`.
[[nodiscard]] uint32_t pulseWidthUs(double command, const OutputMapConfig_t& config);

} // namespace core
