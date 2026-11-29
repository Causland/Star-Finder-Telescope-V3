/// @file
/// What one axis may do this tick, as decided by the safety supervisor.

#pragma once

namespace core
{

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

} // namespace core
