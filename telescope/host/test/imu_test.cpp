/// @file
/// Imu turns scripted samples into filtered tube elevation and plausibility.

#include "core/hw/imu_sensor.hpp"
#include "core/imu/imu.hpp"
#include "core/vec3.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>

namespace
{

constexpr core::ImuConfig_t CONFIG{
    .gravityToleranceG = 0.1,
    .filterTimeConstantUs = 100'000,
    .staleTimeoutUs = 200'000,
};

constexpr core::Vec3_t LEVEL{.x = 0.0, .y = 0.0, .z = 1.0};  ///< Gravity at 0° elevation.
constexpr core::Vec3_t ZENITH{.x = 1.0, .y = 0.0, .z = 0.0}; ///< Gravity at 90° elevation.

/// A sample without a magnetometer reading.
///
/// @param[in] accelG the acceleration, in g.
/// @param[in] atUs the sample's time, in µs.
///
/// @return the sample.
core::ImuSample_t sample(const core::Vec3_t& accelG, uint64_t atUs)
{
  return {.accelG = accelG, .magUT = std::nullopt, .atUs = atUs};
}

/// Step with a fresh sample, at the sample's own time.
///
/// @param[in,out] imu the component.
/// @param[in] accelG the acceleration, in g.
/// @param[in] atUs the time, in µs.
///
/// @return the snapshot.
core::ImuSnapshot_t feed(core::Imu& imu, const core::Vec3_t& accelG, uint64_t atUs)
{
  return imu.step(atUs, sample(accelG, atUs));
}

} // namespace

TEST(Imu, ElevationFromGravity)
{
  struct Case_t
  {
    core::Vec3_t accelG;
    double elevationDeg{};
  };
  const double rad10{10.0 * std::numbers::pi / 180.0};
  const double rad45{45.0 * std::numbers::pi / 180.0};
  const std::array<Case_t, 4> cases{{
      {.accelG = LEVEL, .elevationDeg = 0.0},
      {.accelG = ZENITH, .elevationDeg = 90.0},
      {.accelG = {.x = std::sin(rad45), .y = 0.0, .z = std::cos(rad45)}, .elevationDeg = 45.0},
      {.accelG = {.x = -std::sin(rad10), .y = std::cos(rad10), .z = 0.0}, .elevationDeg = -10.0},
  }};
  for (const Case_t& c : cases)
  {
    core::Imu imu{CONFIG};
    EXPECT_NEAR(feed(imu, c.accelG, 0).tubeElevationDeg, c.elevationDeg, 1e-9);
  }
}

TEST(Imu, RejectsSamplesFarFromOneG)
{
  core::Imu imu{CONFIG};
  feed(imu, LEVEL, 0);

  const core::ImuSnapshot_t high{feed(imu, {.x = 0.5, .y = 0.0, .z = 1.2}, 20'000)};
  EXPECT_EQ(high.tubeElevationDeg, 0.0);
  ASSERT_TRUE(high.accelG);
  const core::Vec3_t accelG{high.accelG.value_or(core::Vec3_t{})};
  EXPECT_EQ(accelG.x, 0.5);
  EXPECT_EQ(accelG.y, 0.0);
  EXPECT_EQ(accelG.z, 1.2);

  const core::ImuSnapshot_t low{feed(imu, {.x = 0.85, .y = 0.0, .z = 0.0}, 40'000)};
  EXPECT_EQ(low.tubeElevationDeg, 0.0);
}

TEST(Imu, FilterStepResponse)
{
  core::Imu imu{CONFIG};
  feed(imu, LEVEL, 0);

  const double first{feed(imu, ZENITH, 100'000).tubeElevationDeg};
  EXPECT_NEAR(first, 90.0 * (1.0 - std::exp(-1.0)), 1e-6);

  const double second{feed(imu, ZENITH, 150'000).tubeElevationDeg};
  EXPECT_NEAR(second, first + ((90.0 - first) * (1.0 - std::exp(-0.5))), 1e-6);
}

TEST(Imu, RepeatedSampleIsIgnored)
{
  core::Imu imu{CONFIG};
  feed(imu, LEVEL, 0);
  const core::ImuSample_t repeated{sample(ZENITH, 100'000)};
  const double first{imu.step(100'000, repeated).tubeElevationDeg};
  EXPECT_EQ(imu.step(110'000, repeated).tubeElevationDeg, first);
}

TEST(Imu, PlausibilityAgesAndReturns)
{
  core::Imu imu{CONFIG};
  EXPECT_FALSE(imu.step(0, std::nullopt).plausible);
  EXPECT_TRUE(feed(imu, LEVEL, 0).plausible);
  EXPECT_TRUE(imu.step(200'000, std::nullopt).plausible);
  EXPECT_FALSE(imu.step(200'001, std::nullopt).plausible);
  EXPECT_TRUE(feed(imu, LEVEL, 300'000).plausible);
}

TEST(Imu, SampleNewerThanNowIsPlausible)
{
  // The reader task can publish between the tick reading the clock and reading the sample.
  core::Imu imu{CONFIG};
  EXPECT_TRUE(imu.step(1'000, sample(LEVEL, 1'005)).plausible);
}

TEST(Imu, RejectedRunMakesImplausible)
{
  core::Imu imu{CONFIG};
  feed(imu, LEVEL, 0);
  constexpr core::Vec3_t SHAKEN{.x = 0.0, .y = 0.0, .z = 1.5};
  for (uint64_t atUs{20'000}; atUs <= 200'000; atUs += 20'000)
  {
    EXPECT_TRUE(feed(imu, SHAKEN, atUs).plausible) << atUs;
  }
  EXPECT_FALSE(feed(imu, SHAKEN, 220'000).plausible);
}

TEST(Imu, MagnetometerPassesThrough)
{
  core::Imu imu{CONFIG};
  const core::ImuSnapshot_t with{imu.step(
      0, core::ImuSample_t{
             .accelG = LEVEL, .magUT = core::Vec3_t{.x = 10.0, .y = 20.0, .z = 30.0}, .atUs = 0})};
  ASSERT_TRUE(with.magUT);
  const core::Vec3_t magUT{with.magUT.value_or(core::Vec3_t{})};
  EXPECT_EQ(magUT.x, 10.0);
  EXPECT_EQ(magUT.y, 20.0);
  EXPECT_EQ(magUT.z, 30.0);

  EXPECT_FALSE(feed(imu, LEVEL, 20'000).magUT);
}

TEST(Imu, ApplyChangesTheGravityTolerance)
{
  core::Imu imu{CONFIG};
  const core::Vec3_t heavy{.x = 0.0, .y = 0.0, .z = 1.15};
  EXPECT_FALSE(feed(imu, heavy, 0).plausible);

  imu.apply({.gravityToleranceG = 0.2, .filterTimeConstantUs = 100'000, .staleTimeoutUs = 200'000});
  EXPECT_TRUE(feed(imu, heavy, 20'000).plausible);
}
