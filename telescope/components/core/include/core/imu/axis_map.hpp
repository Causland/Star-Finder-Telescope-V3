/// @file
/// How a sensor chip is mounted on the tube: which chip axis lies along each tube axis.

#pragma once

#include "core/vec3.hpp"

#include <array>
#include <cstddef>
#include <optional>
#include <string_view>

namespace core
{

/// Maps a vector from a sensor chip's axes to the tube frame.
///
/// The tube frame: x along the tube toward its sky end, y along the elevation axis, z
/// completing the frame. The default is the identity.
struct AxisMap_t
{
  /// Per tube axis (x, y, z), the chip axis along it: 0 = x, 1 = y, 2 = z.
  std::array<std::size_t, 3> chipAxis{0, 1, 2};
  std::array<bool, 3> negate{}; ///< Per tube axis, whether that chip axis points the other way.
};

/// Parse an axis map from its build-config form, `"<s><a>,<s><a>,<s><a>"` with `s` one of
/// `+-` and `a` one of `xyz`: the signed chip axis along tube x, y, and z, in that order.
///
/// For example, `"+y,-x,+z"` means tube = (chip.y, −chip.x, chip.z). A map that mirrors
/// instead of rotating is accepted.
///
/// @param[in] text the string.
///
/// @return the map, or `std::nullopt` unless the string has exactly that form and names each
///         chip axis once.
[[nodiscard]] std::optional<AxisMap_t> parseAxisMap(std::string_view text);

/// Express a chip-frame vector in the tube frame.
///
/// @param[in] map the sensor's mounting; each `chipAxis` entry is 0, 1, or 2.
/// @param[in] chip the vector in the chip's axes.
///
/// @return the vector in the tube frame, in the same units.
[[nodiscard]] Vec3_t toTube(const AxisMap_t& map, const Vec3_t& chip);

} // namespace core
