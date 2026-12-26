/// @file
/// Manual control: the az/el target from a `ManualMove`, a rate or a go-to.

#pragma once

#include "core/az_el.hpp"
#include "core/permit.hpp"

#include <cstdint>
#include <optional>
#include <variant>

namespace core
{

/// An az/el rate.
struct AzElRate_t
{
  double azDps{}; ///< Azimuth rate, in axis °/s.
  double elDps{}; ///< Elevation rate, in axis °/s.
};

/// A manual target: a rate (`AzElRate_t`) or a go-to (`AzEl_t`, axis angles).
using ManualTarget = std::variant<AzElRate_t, AzEl_t>;

/// How long elevation may stay blocked before a go-to gives up on it, in µs. Longer than the
/// supervisor's default implausible-IMU timeout, so a go-to pauses through a short IMU dropout
/// and gives up only at a limit.
inline constexpr uint64_t GO_TO_BLOCKED_TIMEOUT_US{1'000'000};

/// Gives the az/el target in Manual mode.
///
/// A rate integrates from the current position, so the target is never more than one
/// tick ahead of the axis: when a direction is blocked, the target does not run away. A
/// go-to holds its angles until both shapers report settled, then gives none, so the
/// outputs stop and the mode stays Manual. An elevation blocked for
/// `GO_TO_BLOCKED_TIMEOUT_US` (a limit switch or the horizon) takes the angle it stopped at as
/// its target: azimuth still finishes, the go-to then ends, and elevation does not move again
/// when the block clears. Azimuth has no limits, so it is never blocked. It does not decide
/// the mode or read hardware.
class ManualControl
{
public:
  /// Start a new manual move, replacing any current one (an accepted `EnterManual`).
  ///
  /// @param[in] target the rate or go-to.
  void set(const ManualTarget& target);

  /// Drop the manual move (`StopManual`, or leaving Manual).
  void clear();

  /// This tick's az/el target. Call once per tick in Manual.
  ///
  /// @param[in] nowUs the current telescope time, in µs; a rate integrates over the time
  ///            since the previous call.
  /// @param[in] positionDeg the current position per axis: the previous tick's shaped
  ///            position, or the measured angle while that axis's shaper is idle.
  /// @param[in] settled the previous tick's az and el shapers both reported settled.
  /// @param[in] elPermit this tick's elevation permit.
  ///
  /// @return the target, or none when there is no move or a go-to has settled.
  [[nodiscard]] std::optional<AzEl_t> target(uint64_t nowUs, const AzEl_t& positionDeg,
                                             bool settled, const Permit_t& elPermit);

  /// The current manual move, for telemetry.
  ///
  /// @return the move, or none.
  [[nodiscard]] const std::optional<ManualTarget>& snapshot() const;

private:
  std::optional<ManualTarget> m_target;       ///< The current move, or none.
  std::optional<uint64_t> m_lastUs;           ///< Time of the previous `target` call since `set`.
  std::optional<uint64_t> m_elBlockedSinceUs; ///< Since when a go-to's elevation is blocked.
};

} // namespace core
