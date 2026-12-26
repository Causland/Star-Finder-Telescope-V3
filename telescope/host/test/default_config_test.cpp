/// @file
/// Tests for the firmware's default configuration: it describes the real mount.

#include "core/axis_id.hpp"
#include "core/config/config.hpp"
#include "core/config/default_config.hpp"

#include <gtest/gtest.h>

#include <cstddef>

namespace
{

TEST(DefaultConfig, AzimuthAndElevationAreGearedSixToOne)
{
  for (const std::size_t axis : {std::size_t{core::AZ}, std::size_t{core::EL}})
  {
    EXPECT_EQ(core::DEFAULT_CONFIG.control.axes.at(axis).gearRatio, 6.0);
    EXPECT_EQ(core::DEFAULT_CONFIG.control.axes.at(axis).holdBandDeg, 0.4);
    EXPECT_EQ(core::DEFAULT_CONFIG.control.shapers.at(axis).settleToleranceDeg, 0.4);
  }
}

TEST(DefaultConfig, FocusIsDrivenDirectly)
{
  EXPECT_EQ(core::DEFAULT_CONFIG.control.axes.at(core::FOCUS).gearRatio, 1.0);
  EXPECT_EQ(core::DEFAULT_CONFIG.control.axes.at(core::FOCUS).holdBandDeg, 3.0);
  EXPECT_EQ(core::DEFAULT_CONFIG.control.shapers.at(core::FOCUS).settleToleranceDeg, 3.0);
}

TEST(DefaultConfig, IsValid)
{
  EXPECT_TRUE(core::validateConfig(core::DEFAULT_CONFIG).has_value());
}

} // namespace
