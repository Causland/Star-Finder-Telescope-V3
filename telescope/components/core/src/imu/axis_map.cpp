/// @file
/// Axis map parsing and application.

#include "core/imu/axis_map.hpp"

#include "core/vec3.hpp"

#include <array>
#include <cstddef>
#include <optional>
#include <string_view>

namespace core
{
namespace
{
/// Characters per entry, including the comma after it: `+x,`.
constexpr std::size_t ENTRY_STRIDE{3};

/// Length of a whole map: three entries, with no comma after the last.
constexpr std::size_t TEXT_LENGTH{(3 * ENTRY_STRIDE) - 1};

/// Chip axis letters, in `AxisMap_t::chipAxis` order.
constexpr std::string_view AXIS_LETTERS{"xyz"};
} // namespace

std::optional<AxisMap_t> parseAxisMap(std::string_view text)
{
  if (text.size() != TEXT_LENGTH)
  {
    return std::nullopt;
  }
  AxisMap_t map;
  std::array<bool, 3> used{};
  for (std::size_t i{}; i < map.chipAxis.size(); ++i)
  {
    const std::string_view entry{text.substr(i * ENTRY_STRIDE, ENTRY_STRIDE)};
    const std::size_t axis{AXIS_LETTERS.find(entry[1])};
    const bool signOk{entry[0] == '+' || entry[0] == '-'};
    const bool separatorOk{entry.size() < ENTRY_STRIDE || entry[2] == ','};
    if (!signOk || !separatorOk || axis == std::string_view::npos || used.at(axis))
    {
      return std::nullopt;
    }
    used.at(axis) = true;
    map.chipAxis.at(i) = axis;
    map.negate.at(i) = entry[0] == '-';
  }
  return map;
}

Vec3_t toTube(const AxisMap_t& map, const Vec3_t& chip)
{
  const std::array<double, 3> in{chip.x, chip.y, chip.z};
  const auto along{[&](std::size_t tubeAxis)
                   {
                     const double value{in.at(map.chipAxis.at(tubeAxis))};
                     return map.negate.at(tubeAxis) ? -value : value;
                   }};
  return {.x = along(0), .y = along(1), .z = along(2)};
}

} // namespace core
