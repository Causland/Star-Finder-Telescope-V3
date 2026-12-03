/// @file
/// Names for the telescope's three axes, used to index per-axis arrays.

#pragma once

#include <cstddef>
#include <cstdint>

namespace core
{

/// One of the telescope's axes; its value is the index into per-axis arrays.
enum class AxisId : uint8_t
{
  AZ,    ///< Azimuth.
  EL,    ///< Elevation; positive is up.
  FOCUS, ///< Focuser; positive is outward.
};

/// Number of axes, the size of every per-axis array.
inline constexpr std::size_t AXIS_COUNT{3};

/// The index of an axis in a per-axis array.
///
/// @param[in] axis the axis.
///
/// @return its index, in [0, AXIS_COUNT).
[[nodiscard]] constexpr std::size_t index(AxisId axis)
{
  return static_cast<std::size_t>(axis);
}

/// @name Axis indices
/// Index of each axis in a per-axis array.
/// @{
inline constexpr std::size_t AZ{index(AxisId::AZ)};
inline constexpr std::size_t EL{index(AxisId::EL)};
inline constexpr std::size_t FOCUS{index(AxisId::FOCUS)};
/// @}

} // namespace core
