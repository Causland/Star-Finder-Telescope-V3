/// @file
/// A shaped axis setpoint: where the axis should be, and how fast that point is moving.

#pragma once

namespace core
{

/// One tick's shaped setpoint for one axis.
struct Setpoint_t
{
  double positionDeg{}; ///< Setpoint angle, in axis degrees.
  double velocityDps{}; ///< Setpoint velocity, in axis °/s; the axis feeds it forward.
};

} // namespace core
