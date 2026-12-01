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
  /// Shaft speed just past the deadband, in °/s: the slowest the servo turns. With
  /// `maxSpeedDps`, describes the servo's speed curve for feedforward.
  double minSpeedDps{};
  /// Shaft speed at `maxOffsetUs`, in °/s. At or below `minSpeedDps`, feedforward is off.
  double maxSpeedDps{};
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

/// The speed command that turns the shaft at `shaftDps`: the inverse of `pulseWidthUs`
/// through the servo's speed curve, which rises linearly from `minSpeedDps` just past the
/// deadband to `maxSpeedDps` at the full offset.
///
/// @param[in] shaftDps the wanted shaft speed, in °/s; positive is a pulse above center.
/// @param[in] config the servo's pulse widths and speed curve.
///
/// @return the speed command, in [-1, 1]; 0 at or below `minSpeedDps` (the servo cannot
///         turn that slowly) or when the speed curve is not configured.
[[nodiscard]] double speedCommand(double shaftDps, const OutputMapConfig_t& config);

} // namespace core
