/// @file
/// PID controller from axis angle error to a speed command.

#pragma once

#include <cstdint>

namespace core
{

/// Gains and limits for one PidController.
struct PidConfig_t
{
  double kP{};                   ///< Proportional gain, command per degree of error.
  double kI{};                   ///< Integral gain, command per degree-second of error.
  double kD{};                   ///< Derivative gain, command per °/s of measured motion.
  double integralLimit{};        ///< Largest magnitude of the integral term, in command units.
  uint64_t derivativeFilterUs{}; ///< Time constant of the derivative's low-pass filter, in µs.
};

/// Closes the loop from a setpoint to a measured axis angle for one continuous servo.
///
/// The output is a speed command in [-1, 1]; positive drives the angle up. The integral
/// term is clamped to `integralLimit` and does not grow while the output is saturated
/// in the direction of the error (anti-windup). The derivative acts on the measured
/// angle, not the error, so a setpoint step gives no kick.
///
/// Does not decide whether the axis may move; the axis applies the supervisor's permit.
class PidController
{
public:
  /// Create a controller with no history.
  ///
  /// @param[in] config gains and limits.
  explicit PidController(const PidConfig_t& config);

  /// Replace the gains and limits; takes effect on the next update. History is kept.
  ///
  /// @param[in] config gains and limits.
  void apply(const PidConfig_t& config);

  /// Run one control step.
  ///
  /// The first update after construction or `reset()` has no time step, so it gives
  /// the proportional term only.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  /// @param[in] setpointDeg the target angle, in degrees.
  /// @param[in] measuredDeg the measured angle, in degrees.
  ///
  /// @return the speed command, in [-1, 1].
  [[nodiscard]] double update(uint64_t nowUs, double setpointDeg, double measuredDeg);

  /// Forget all history: integral term, derivative, and the previous measurement.
  void reset();

private:
  PidConfig_t m_config;    ///< Gains and limits.
  bool m_hasLast{};        ///< True once an update has run since construction or reset.
  uint64_t m_lastUs{};     ///< Time of the previous update, in µs.
  double m_lastMeasDeg{};  ///< Measured angle at the previous update, in degrees.
  double m_integralTerm{}; ///< Accumulated integral term, in command units.
  double m_rateDps{};      ///< Filtered measured rate, in °/s.
};

} // namespace core
