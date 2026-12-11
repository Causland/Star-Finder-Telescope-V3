/// @file
/// The IMU axis map: parsing the build-config strings and mapping chip axes to the tube frame.

#include "core/imu/axis_map.hpp"
#include "core/vec3.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <optional>
#include <string_view>

TEST(AxisMap, ParsesIdentity)
{
  const std::optional<core::AxisMap_t> parsed{core::parseAxisMap("+x,+y,+z")};
  ASSERT_TRUE(parsed);
  const core::AxisMap_t map{parsed.value_or(core::AxisMap_t{})};
  EXPECT_EQ(map.chipAxis, (std::array<std::size_t, 3>{0, 1, 2}));
  EXPECT_EQ(map.negate, (std::array<bool, 3>{false, false, false}));
}

TEST(AxisMap, ParsesPermutationWithSigns)
{
  const std::optional<core::AxisMap_t> parsed{core::parseAxisMap("+y,-x,+z")};
  ASSERT_TRUE(parsed);
  const core::AxisMap_t map{parsed.value_or(core::AxisMap_t{})};
  const core::Vec3_t tube{core::toTube(map, {.x = 1.0, .y = 2.0, .z = 3.0})};
  EXPECT_EQ(tube.x, 2.0);
  EXPECT_EQ(tube.y, -1.0);
  EXPECT_EQ(tube.z, 3.0);
}

TEST(AxisMap, RejectsMalformed)
{
  constexpr std::array<std::string_view, 8> MALFORMED{
      "", "+x,+y", "+x,+y,+z,", "x,+y,+z", "+x,+x,+z", "+w,+y,+z", " +x,+y,+z", "+X,+y,+z",
  };
  for (const std::string_view text : MALFORMED)
  {
    EXPECT_FALSE(core::parseAxisMap(text)) << '"' << text << '"';
  }
}
