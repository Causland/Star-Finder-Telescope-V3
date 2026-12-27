/// @file
/// Tests for sim::ImuModel and sim::SimImu.

#include "core/axis_id.hpp"
#include "core/hw/imu_sensor.hpp"
#include "core/imu/imu.hpp"
#include "core/vec3.hpp"
#include "sim/clock.hpp"
#include "sim/imu.hpp"
#include "sim/mount.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <numbers>
#include <optional>

namespace
{

/// The firmware's IMU defaults.
constexpr core::ImuConfig_t IMU_CONFIG{
    .gravityToleranceG = 0.1, .filterTimeConstantUs = 100'000, .staleTimeoutUs = 200'000};

/// @param[in] deg an angle, in degrees.
/// @return its sine.
double sinDeg(double deg)
{
  return std::sin(deg * std::numbers::pi / 180.0);
}

/// @param[in] deg an angle, in degrees.
/// @return its cosine.
double cosDeg(double deg)
{
  return std::cos(deg * std::numbers::pi / 180.0);
}

/// @param[in] v a vector.
/// @return its length.
double norm(const core::Vec3_t& v)
{
  return std::hypot(v.x, v.y, v.z);
}

/// @param[in] azDeg the starting azimuth axis angle, in degrees.
/// @param[in] elDeg the starting elevation axis angle, in degrees.
/// @return a mount at rest at that pose.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): test helper; az then el, named.
sim::MountParams_t mountAt(double azDeg, double elDeg)
{
  sim::MountParams_t params{};
  params.axes.at(core::AZ).startDeg = azDeg;
  params.axes.at(core::EL).startDeg = elDeg;
  return params;
}

/// @param[in] change sets some fields.
/// @return the default params with those fields changed.
template <typename Change>
sim::ImuParams_t paramsWith(Change change)
{
  sim::ImuParams_t params{};
  change(params);
  return params;
}

/// A tilted, turned base with noise, as a scenario might have it.
sim::ImuParams_t tiltedNoisy()
{
  return {.baseHeadingDeg = 137.0,
          .basePitchDeg = 3.0,
          .baseRollDeg = -2.0,
          .field = {},
          .accelBiasG = {},
          .accelNoiseG = 0.002,
          .magBiasUT = {},
          .magNoiseUT = 0.3,
          .samplePeriodUs = 20'000,
          .seed = 7};
}

TEST(SimImu, CoreElevationMatchesTheTrueTubeElevation)
{
  const sim::ImuParams_t params{tiltedNoisy()};
  const sim::ImuModel truthModel{params};
  const sim::Clock clock;
  for (int azStep{-4}; azStep <= 4; ++azStep)
  {
    for (int elStep{-1}; elStep <= 18; ++elStep)
    {
      const double azDeg{45.0 * azStep};
      const double elDeg{5.0 * elStep};
      sim::Mount mount{mountAt(azDeg, elDeg)};
      sim::SimImu imu{mount, clock, params};
      core::Imu coreImu{IMU_CONFIG};

      const core::ImuSnapshot_t snapshot{coreImu.step(0, imu.readAt(0))};

      ASSERT_TRUE(snapshot.plausible);
      EXPECT_NEAR(snapshot.tubeElevationDeg, truthModel.tubeElevationDeg(azDeg, elDeg), 0.5)
          << "az " << azDeg << " el " << elDeg;
    }
  }
}

TEST(ImuModel, LevelBaseTubeElevationIsTheElevationAxisAngle)
{
  const sim::ImuModel model{paramsWith([](sim::ImuParams_t& p) { p.baseHeadingDeg = 33.0; })};

  for (int step{-1}; step <= 9; ++step)
  {
    const double elDeg{10.0 * step};
    EXPECT_NEAR(model.tubeElevationDeg(71.0, elDeg), elDeg, 1e-9);
  }
}

TEST(ImuModel, LevelBaseTubeAzimuthIsTheHeadingPlusTheAzimuthAxisAngle)
{
  const sim::ImuModel model{paramsWith([](sim::ImuParams_t& p) { p.baseHeadingDeg = 20.0; })};

  EXPECT_NEAR(model.tubeAzimuthDeg(0.0, 30.0), 20.0, 1e-9);
  EXPECT_NEAR(model.tubeAzimuthDeg(90.0, 10.0), 110.0, 1e-9);
  EXPECT_NEAR(model.tubeAzimuthDeg(-30.0, 45.0), 350.0, 1e-9);
  EXPECT_NEAR(model.tubeAzimuthDeg(400.0, 0.0), 60.0, 1e-9);
}

TEST(ImuModel, TiltedBaseTubeAzimuthOnTheBaseFrameAxes)
{
  // Pitched forward side up: pointing forward or back, the tube stays in the vertical plane
  // through forward, so its azimuth is the heading or its opposite.
  const sim::ImuModel model{paramsWith(
      [](sim::ImuParams_t& p)
      {
        p.baseHeadingDeg = 20.0;
        p.basePitchDeg = 5.0;
      })};

  EXPECT_NEAR(model.tubeAzimuthDeg(0.0, 20.0), 20.0, 1e-9);
  EXPECT_NEAR(model.tubeAzimuthDeg(180.0, 20.0), 200.0, 1e-9);
  // Past the zenith (88° on the axis plus the 5° pitch), the sky end points backward.
  EXPECT_NEAR(model.tubeAzimuthDeg(0.0, 88.0), 200.0, 1e-9);
}

TEST(ImuModel, LevelBaseAccelDoesNotDependOnAzimuth)
{
  const sim::ImuModel model{paramsWith([](sim::ImuParams_t& p) { p.baseHeadingDeg = 33.0; })};
  constexpr double EL_DEG{30.0};

  for (int step{-12}; step <= 12; ++step)
  {
    const double azDeg{30.0 * step};
    const core::Vec3_t accel{model.truth(azDeg, EL_DEG).accelG};
    EXPECT_DOUBLE_EQ(accel.x, sinDeg(EL_DEG)) << "az " << azDeg;
    EXPECT_DOUBLE_EQ(accel.y, 0.0) << "az " << azDeg;
    EXPECT_DOUBLE_EQ(accel.z, cosDeg(EL_DEG)) << "az " << azDeg;
  }
}

TEST(ImuModel, LevelBaseMagTurnsWithAzimuthAboutTheVertical)
{
  // No declination, heading 0: azimuth axis angle is the tube's compass azimuth.
  const sim::ImuModel model{
      paramsWith([](sim::ImuParams_t& p)
                 { p.field = {.totalUT = 50.0, .inclinationDeg = 60.0, .declinationDeg = 0.0}; })};
  const double horizontalUT{50.0 * cosDeg(60.0)};
  const double downUT{50.0 * sinDeg(60.0)};

  for (int step{}; step < 12; ++step)
  {
    const double azDeg{30.0 * step};
    // Tube level: x forward, y left, z up. Pointing azimuth a, north is a to the left.
    const core::Vec3_t mag{model.truth(azDeg, 0.0).magUT};
    EXPECT_NEAR(mag.x, horizontalUT * cosDeg(azDeg), 1e-9) << "az " << azDeg;
    EXPECT_NEAR(mag.y, horizontalUT * sinDeg(azDeg), 1e-9) << "az " << azDeg;
    EXPECT_NEAR(mag.z, -downUT, 1e-9) << "az " << azDeg;
  }
}

TEST(ImuModel, DeclinationAndHeadingTurnTheField)
{
  // Magnetic north 10° east of true north, base forward 25° east: at az 0, magnetic north is
  // 15° to the left of the tube.
  const sim::ImuModel model{paramsWith(
      [](sim::ImuParams_t& p)
      {
        p.baseHeadingDeg = 25.0;
        p.field = {.totalUT = 50.0, .inclinationDeg = 0.0, .declinationDeg = 10.0};
      })};

  const core::Vec3_t mag{model.truth(0.0, 0.0).magUT};

  EXPECT_NEAR(mag.x, 50.0 * cosDeg(15.0), 1e-9);
  EXPECT_NEAR(mag.y, 50.0 * sinDeg(15.0), 1e-9);
}

TEST(ImuModel, MagnitudesAreOneGAndTheTotalField)
{
  const sim::ImuModel model{tiltedNoisy()};

  const sim::TubeVectors_t truth{model.truth(123.0, 47.0)};

  EXPECT_NEAR(norm(truth.accelG), 1.0, 1e-12);
  EXPECT_NEAR(norm(truth.magUT), 50.0, 1e-9);
}

TEST(ImuModel, BasePitchRaisesTheTubeTowardForward)
{
  const sim::ImuModel model{paramsWith([](sim::ImuParams_t& p) { p.basePitchDeg = 5.0; })};

  const core::Vec3_t forward{model.truth(0.0, 20.0).accelG};
  const core::Vec3_t backward{model.truth(180.0, 20.0).accelG};
  const core::Vec3_t right{model.truth(90.0, 0.0).accelG};

  EXPECT_NEAR(forward.x, sinDeg(25.0), 1e-12);
  EXPECT_NEAR(backward.x, sinDeg(15.0), 1e-12);
  // Pointing right, the axle points forward, the raised side: up has a +y part.
  EXPECT_NEAR(right.x, 0.0, 1e-12);
  EXPECT_NEAR(right.y, sinDeg(5.0), 1e-12);
}

TEST(ImuModel, BaseRollTiltsTheAxle)
{
  const sim::ImuModel model{paramsWith([](sim::ImuParams_t& p) { p.baseRollDeg = 4.0; })};

  const core::Vec3_t ahead{model.truth(0.0, 0.0).accelG};
  const core::Vec3_t left{model.truth(-90.0, 0.0).accelG};

  // Pointing forward, the left side is raised: the axle (y, left) tilts up.
  EXPECT_NEAR(ahead.x, 0.0, 1e-12);
  EXPECT_NEAR(ahead.y, sinDeg(4.0), 1e-12);
  // Pointing left, the tube is raised.
  EXPECT_NEAR(left.x, sinDeg(4.0), 1e-12);
}

TEST(ImuModel, SameSeedGivesTheSameNoise)
{
  sim::ImuModel first{tiltedNoisy()};
  sim::ImuModel second{tiltedNoisy()};

  const core::ImuSample_t a{first.sample(0, 10.0, 20.0)};
  const core::ImuSample_t b{second.sample(0, 10.0, 20.0)};

  EXPECT_EQ(a.accelG.x, b.accelG.x);
  if (!a.magUT || !b.magUT)
  {
    FAIL() << "no magnetometer reading";
  }
  EXPECT_EQ(a.magUT->z, b.magUT->z);
}

TEST(ImuModel, BiasIsAdded)
{
  sim::ImuModel model{paramsWith(
      [](sim::ImuParams_t& p)
      {
        p.accelBiasG = {.x = 0.01, .y = 0.02, .z = 0.03};
        p.magBiasUT = {.x = 1.0, .y = 2.0, .z = 3.0};
      })};

  const sim::TubeVectors_t truth{model.truth(0.0, 0.0)};
  const core::ImuSample_t sample{model.sample(0, 0.0, 0.0)};

  EXPECT_DOUBLE_EQ(sample.accelG.z, truth.accelG.z + 0.03);
  if (!sample.magUT)
  {
    FAIL() << "no magnetometer reading";
  }
  EXPECT_DOUBLE_EQ(sample.magUT->y, truth.magUT.y + 2.0);
}

TEST(SimImu, ReturnsTheSameSampleUntilTheNextPeriod)
{
  sim::Mount mount{mountAt(0.0, 45.0)};
  const sim::Clock clock;
  sim::SimImu imu{mount, clock, tiltedNoisy()};

  const std::optional<core::ImuSample_t> first{imu.readAt(20'000)};
  const std::optional<core::ImuSample_t> again{imu.readAt(39'999)};
  const std::optional<core::ImuSample_t> next{imu.readAt(40'000)};

  if (!first || !again || !next)
  {
    FAIL() << "no sample";
  }
  EXPECT_EQ(first->atUs, 20'000U);
  EXPECT_EQ(again->atUs, 20'000U);
  EXPECT_EQ(again->accelG.x, first->accelG.x);
  EXPECT_EQ(next->atUs, 40'000U);
  EXPECT_NE(next->accelG.x, first->accelG.x);
}

TEST(SimImu, FollowsTheMount)
{
  sim::Mount mount{mountAt(0.0, 10.0)};
  const sim::Clock clock;
  sim::SimImu imu{mount, clock, sim::ImuParams_t{}};

  mount.setPulseUs(0, core::AxisId::EL, 1506 + 220);
  const std::optional<core::ImuSample_t> sample{imu.readAt(100'000)};
  const double elDeg{mount.truth(100'000).axes.at(core::EL).axisDeg};

  if (!sample)
  {
    FAIL() << "no sample";
  }
  ASSERT_GT(elDeg, 20.0);
  EXPECT_NEAR(sample->accelG.x, sinDeg(elDeg), 1e-12);
}

TEST(ImuModel, SeesTheSkyAlongTheTube)
{
  const sim::ImuModel model{paramsWith(
      [](sim::ImuParams_t& p)
      {
        p.baseHeadingDeg = 20.0;
        p.basePitchDeg = 3.0;
        p.baseRollDeg = -2.0;
      })};
  const double azDeg{model.tubeAzimuthDeg(50.0, 40.0)};
  const double elDeg{model.tubeElevationDeg(50.0, 40.0)};

  const auto middle{model.seenAlongTube(50.0, 40.0, azDeg, elDeg)};
  if (!middle)
  {
    FAIL() << "not seen";
  }
  EXPECT_NEAR(middle->rightDeg, 0.0, 1e-9);
  EXPECT_NEAR(middle->upDeg, 0.0, 1e-9);

  // Turning the axes toward a point brings it to the middle: seen from here it is right and up.
  const auto ahead{model.seenAlongTube(50.0, 40.0, model.tubeAzimuthDeg(51.0, 40.5),
                                       model.tubeElevationDeg(51.0, 40.5))};
  if (!ahead)
  {
    FAIL() << "not seen";
  }
  EXPECT_NEAR(ahead->rightDeg, std::cos(40.0 * std::numbers::pi / 180.0), 0.01);
  EXPECT_NEAR(ahead->upDeg, 0.5, 0.01);

  EXPECT_FALSE(model.seenAlongTube(50.0, 40.0, azDeg + 180.0, -elDeg).has_value());
}

} // namespace
