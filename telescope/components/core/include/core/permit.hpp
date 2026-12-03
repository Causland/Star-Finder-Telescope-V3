/// @file
/// What one axis may do this tick, as decided by the safety supervisor.

#pragma once

namespace core
{

/// Speed and acceleration caps for one axis.
struct AxisCaps_t
{
  double maxRateDps{};   ///< Speed cap, in °/s.
  double maxAccelDps2{}; ///< Acceleration cap, in °/s².
};

/// The supervisor's decision for one axis.
///
/// Default-constructed, a permit is "outputs off": the safe state.
struct Permit_t
{
  bool outputsOff{true}; ///< True: no pulses at all (the servo is unpowered).
  bool allowPositive{};  ///< True: the axis may move toward positive angles.
  bool allowNegative{};  ///< True: the axis may move toward negative angles.
  double maxRateDps{};   ///< Speed cap for the shaper, in °/s.
  double maxAccelDps2{}; ///< Acceleration cap for the shaper, in °/s².
};

/// A permit that lets an axis move both ways within its caps.
///
/// @param[in] caps the axis's caps.
///
/// @return the permit.
[[nodiscard]] constexpr Permit_t movePermit(const AxisCaps_t& caps)
{
  return {.outputsOff = false,
          .allowPositive = true,
          .allowNegative = true,
          .maxRateDps = caps.maxRateDps,
          .maxAccelDps2 = caps.maxAccelDps2};
}

/// Whether the permit forbids motion in a direction.
///
/// @param[in] permit the permit.
/// @param[in] direction a signed speed or command; only its sign matters.
///
/// @return true when `direction` is toward a blocked side; false for 0.
[[nodiscard]] constexpr bool blocks(const Permit_t& permit, double direction)
{
  return (direction > 0.0 && !permit.allowPositive) || (direction < 0.0 && !permit.allowNegative);
}

} // namespace core
