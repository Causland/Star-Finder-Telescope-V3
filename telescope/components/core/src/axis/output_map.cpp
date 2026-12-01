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

double speedCommand(double shaftDps, const OutputMapConfig_t& config)
{
  const double span{config.maxSpeedDps - config.minSpeedDps};
  const double speed{std::abs(shaftDps)};
  // Written so NaN also takes this branch.
  if (!(span > 0.0) || !(speed > config.minSpeedDps))
  {
    return 0.0;
  }
  const double magnitude{std::min((speed - config.minSpeedDps) / span, 1.0)};
  return shaftDps > 0.0 ? magnitude : -magnitude;
}

} // namespace core
