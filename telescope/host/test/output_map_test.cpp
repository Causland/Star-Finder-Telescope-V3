/// @file
/// pulseWidthUs maps a speed command to a servo pulse past the deadband.

#include "core/axis/output_map.hpp"

#include <gtest/gtest.h>

#include <limits>

namespace
{

constexpr core::OutputMapConfig_t CONFIG{.centerUs = 1500, .deadbandUs = 30, .maxOffsetUs = 220};

} // namespace

TEST(OutputMap, ZeroIsCenter)
{
  EXPECT_EQ(core::pulseWidthUs(0.0, CONFIG), 1500U);
}

TEST(OutputMap, SmallCommandsStartPastTheDeadband)
{
  EXPECT_EQ(core::pulseWidthUs(0.001, CONFIG), 1530U);
  EXPECT_EQ(core::pulseWidthUs(-0.001, CONFIG), 1470U);
}

TEST(OutputMap, FullCommandIsMaxOffset)
{
  EXPECT_EQ(core::pulseWidthUs(1.0, CONFIG), 1720U);
  EXPECT_EQ(core::pulseWidthUs(-1.0, CONFIG), 1280U);
}

TEST(OutputMap, ScalesLinearlyBetweenDeadbandAndMaxOffset)
{
  // 30 + 0.5 × (220 − 30) = 125.
  EXPECT_EQ(core::pulseWidthUs(0.5, CONFIG), 1625U);
  EXPECT_EQ(core::pulseWidthUs(-0.5, CONFIG), 1375U);
}

TEST(OutputMap, CommandsBeyondOneAreClamped)
{
  EXPECT_EQ(core::pulseWidthUs(3.0, CONFIG), 1720U);
  EXPECT_EQ(core::pulseWidthUs(-3.0, CONFIG), 1280U);
}

TEST(OutputMap, NotANumberIsCenter)
{
  EXPECT_EQ(core::pulseWidthUs(std::numeric_limits<double>::quiet_NaN(), CONFIG), 1500U);
}
