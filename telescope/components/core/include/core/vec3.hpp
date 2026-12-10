/// @file
/// A three-component vector.

#pragma once

namespace core
{

/// A three-component vector. Its units are given by the field name at each use, such as
/// `magUT` (µT) or `accelG` (g).
struct Vec3_t
{
  double x{}; ///< X component.
  double y{}; ///< Y component.
  double z{}; ///< Z component.
};

} // namespace core
