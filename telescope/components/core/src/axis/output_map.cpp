/// @file
/// Speed command to continuous-servo pulse width.

#include "core/axis/output_map.hpp"

#include <algorithm>
#include <cmath>

namespace core
{

uint32_t pulseWidthUs(double command, const OutputMapConfig_t& config)
{
  // Written so NaN also takes this branch.
  if (!(std::abs(command) > 0.0))
  {
    return config.centerUs;
  }

  const double magnitude{std::min(std::abs(command), 1.0)};
  const double span{static_cast<double>(config.maxOffsetUs) - config.deadbandUs};
  const double offsetUs{
      std::min(config.deadbandUs + (magnitude * span), static_cast<double>(config.maxOffsetUs))};
  const auto offset{static_cast<uint32_t>(std::lround(offsetUs))};
  return command > 0.0 ? config.centerUs + offset : config.centerUs - offset;
}

} // namespace core
