/// @file
/// Focus control: the focus target from a `Focus` move, a go-to or a jog.

#pragma once

#include "core/permit.hpp"

#include <cstdint>
#include <optional>

namespace core
{

/// How a focus move's angle is meant.
enum class FocusMoveKind : uint8_t
{
  GO_TO, ///< An absolute focus axis angle.
  JOG,   ///< A change relative to the measured focus angle.
};

/// A focus move (D13: positional only).
struct FocusMove_t
{
  FocusMoveKind kind{}; ///< Absolute or relative.
  double deg{};         ///< The angle (go-to) or the change (jog), in axis degrees.
};

/// Gives the focus target in Hold, Manual, and Trajectory.
///
/// A jog is resolved to an absolute target when it is set, so the target does not move
/// while the axis does. The target holds until the focus shaper reports settled, or until
/// the permit blocks the direction toward it (a limit switch), then becomes none, so the
/// output stops. It does not decide the mode or read hardware.
class FocusControl
{
public:
  /// Start a new focus move, replacing any current one (an accepted `Focus`).
  ///
  /// @param[in] move the go-to or jog.
  /// @param[in] measuredDeg this tick's measured focus angle, in degrees; a jog adds to it.
  void set(const FocusMove_t& move, double measuredDeg);

  /// Drop the focus target (supervisor `clearFocus`: entering Fault or Updating).
  void clear();

  /// This tick's focus target. Call once per tick in the modes that move focus.
  ///
  /// @param[in] settled the previous tick's focus shaper reported settled.
  /// @param[in] permit this tick's focus permit; a blocked direction toward the target
  ///            ends the move.
  /// @param[in] measuredDeg this tick's measured focus angle, in degrees.
  ///
  /// @return the target angle, in degrees, or none when there is no target, it has
  ///         settled, or the permit blocks the way to it.
  [[nodiscard]] std::optional<double> target(bool settled, const Permit_t& permit,
                                             double measuredDeg);

  /// The current focus target, for telemetry and the supervisor's `focusTargetActive`.
  ///
  /// @return the target angle, in degrees, or none.
  [[nodiscard]] std::optional<double> snapshot() const;

private:
  std::optional<double> m_targetDeg; ///< The absolute target, or none.
  bool m_started{};                  ///< `target` has been called since `set`.
};

} // namespace core
