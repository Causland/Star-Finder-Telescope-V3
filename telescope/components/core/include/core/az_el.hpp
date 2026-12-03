/// @file
/// An az/el pair of axis angles, the target shape shared by the az/el setpoint sources.

#pragma once

namespace core
{

/// An az/el axis target.
struct AzEl_t
{
  double azDeg{}; ///< Azimuth axis angle, in multi-turn degrees.
  double elDeg{}; ///< Elevation axis angle, in degrees.
};

} // namespace core
