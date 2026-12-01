/// @file
/// One telescope axis: measures it through PulseCapture and drives it through PwmOutput.

#pragma once

#include "core/axis/output_map.hpp"
#include "core/axis/pid_controller.hpp"
#include "core/axis/shaft_unwrapper.hpp"
#include "core/hw/pulse_capture.hpp"
#include "core/hw/pwm_output.hpp"
#include "core/permit.hpp"
#include "core/setpoint/setpoint.hpp"

#include <cstdint>
#include <optional>

namespace core
{

/// The axis's configuration section.
struct AxisConfig_t
{
  ShaftUnwrapperConfig_t feedback{}; ///< Feedback 360 calibration and limits.
  PidConfig_t pid{};                 ///< Controller gains and limits, in axis degrees.
  OutputMapConfig_t output{};        ///< Servo pulse widths.
  double gearRatio{1.0};             ///< Servo shaft turns per axis turn.
  /// True when a pulse above center moves the axis toward negative angles. Set so that
  /// positive means up for elevation (the horizon rule relies on it) and outward for focus.
  bool reversed{};
  /// Hold tolerance, in axis degrees; 0 turns hold off. Once the axis reaches or crosses
  /// the setpoint it sends the center pulse until the error grows past this band. The
  /// servo cannot move slower than a few tens of °/s at the shaft, so without a hold band
  /// it hunts around every target. Hold only starts while the setpoint moves slower than
  /// the servo's minimum speed (`output.minSpeedDps`), so it never stutters a move.
  double holdBandDeg{};
};

/// Published state of one axis.
struct AxisSnapshot_t
{
  double angleDeg{};                 ///< Axis angle since power-on, in degrees.
  uint32_t epoch{};                  ///< Times the turn count was lost since power-on.
  std::optional<double> setpointDeg; ///< Last setpoint, in degrees, or none.
  std::optional<uint32_t> outputUs;  ///< Last pulse width, in µs, or none when stopped.
  bool feedbackOk{};                 ///< False when the last measurement was unusable.
  bool limitLow{};                   ///< Low limit switch; filled in by the control loop.
  bool limitHigh{};                  ///< High limit switch; filled in by the control loop.
};

/// Measures one axis and drives its continuous servo.
///
/// Turns the feedback signal into a multi-turn axis angle, closes the loop from the
/// shaped setpoint to that angle, applies the supervisor's permit, and writes the pulse.
/// It does not decide whether it may move (the permit does) or what lost feedback means
/// for the telescope (it only reports `feedbackOk`).
class Axis
{
public:
  /// Create an axis that has measured nothing and drives nothing.
  ///
  /// @param[in] config the axis's configuration section.
  /// @param[in] capture the servo's feedback signal; must outlive the axis.
  /// @param[in] pwm the servo's pulse output; must outlive the axis.
  Axis(const AxisConfig_t& config, PulseCapture& capture, PwmOutput& pwm);

  /// Replace the configuration; takes effect on the next measure and actuate.
  ///
  /// The angle reference stays as constructed: `gearRatio`, `reversed`, and the duty
  /// calibration (`feedback.dutyMin`, `feedback.dutyMax`) are kept from the constructor's
  /// config, because changing them would move the axis angle with no `epoch` change. They
  /// are reboot-only keys.
  ///
  /// @param[in] config the axis's configuration section.
  void apply(const AxisConfig_t& config);

  /// Read the newest feedback sample and update the axis angle. Call once per tick in
  /// every mode, before anything that uses the angle.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  ///
  /// @return the axis state with this tick's angle.
  [[nodiscard]] AxisSnapshot_t measure(uint64_t nowUs);

  /// Drive the servo toward the setpoint within the permit. Call once per tick, after
  /// measure.
  ///
  /// The command is the setpoint velocity fed forward through the servo's speed curve
  /// (`OutputMapConfig_t::minSpeedDps`, `maxSpeedDps`), plus the controller's correction.
  ///
  /// With no setpoint or an "outputs off" permit, the servo is stopped and the
  /// controller reset. A command toward a blocked direction becomes a center pulse,
  /// and the controller is reset so it does not wind up while held. Holding at the
  /// setpoint (see `AxisConfig_t::holdBandDeg`) also gives a center pulse and resets the
  /// controller.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  /// @param[in] setpoint the shaped setpoint, in degrees and °/s, or none.
  /// @param[in] permit the supervisor's permit for this axis.
  ///
  /// @return the axis state with this tick's setpoint and output.
  AxisSnapshot_t actuate(uint64_t nowUs, std::optional<Setpoint_t> setpoint,
                         const Permit_t& permit);

private:
  /// Zero a command toward a direction the permit blocks, resetting the controller so it
  /// does not wind up while held.
  ///
  /// @param[in] command the controller's speed command, in axis terms.
  /// @param[in] permit the supervisor's permit for this axis.
  ///
  /// @return the command, or 0 if its direction is blocked.
  [[nodiscard]] double applyPermit(double command, const Permit_t& permit);

  /// Update the hold state from this tick's error.
  ///
  /// @param[in] errorDeg setpoint minus measured angle, in axis degrees.
  /// @param[in] slow true when the setpoint moves slower than the servo's minimum speed;
  ///            hold is only allowed then.
  ///
  /// @return true when the axis holds at the setpoint this tick.
  [[nodiscard]] bool updateHold(double errorDeg, bool slow);

  /// +1, or -1 when the axis is reversed.
  ///
  /// @return the sign that turns shaft direction into axis direction, and back.
  [[nodiscard]] double directionSign() const;

  AxisConfig_t m_config;                ///< The axis's configuration section.
  PulseCapture& m_capture;              ///< The servo's feedback signal.
  PwmOutput& m_pwm;                     ///< The servo's pulse output.
  ShaftUnwrapper m_unwrapper;           ///< Feedback to multi-turn shaft angle.
  PidController m_pid;                  ///< Setpoint and angle to speed command.
  AxisSnapshot_t m_snapshot;            ///< Current state.
  bool m_holding{};                     ///< True while holding at the setpoint.
  std::optional<double> m_lastErrorDeg; ///< Previous tick's error, or none since a stop.
};

} // namespace core
