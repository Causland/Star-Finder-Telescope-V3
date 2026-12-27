/// @file
/// Tests for the simulator's scenario: the defaults and the scenario file's keys.

#include "core/axis_id.hpp"
#include "sim/key_value_file.hpp"
#include "sim/mount.hpp"
#include "sim/scenario.hpp"
#include "sim/sim_command.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <cstddef>
#include <expected>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace
{

using ::testing::HasSubstr;

/// @param[in] text scenario file text.
/// @return the default scenario with the text applied, or the error.
std::expected<sim::Scenario_t, sim::KeyValueError_t> scenarioFrom(std::string_view text)
{
  return sim::parseKeyValues(text).and_then(
      [](const std::vector<sim::KeyValue_t>& entries)
      { return sim::applyKeyValues(sim::defaultScenario(), entries); });
}

/// Expect two axes to have the same parameters.
///
/// @param[in] actual the parameters under test.
/// @param[in] expected the parameters wanted.
void expectSameAxis(const sim::AxisParams_t& actual, const sim::AxisParams_t& expected)
{
  EXPECT_EQ(actual.servo.centerUs, expected.servo.centerUs);
  EXPECT_EQ(actual.servo.deadbandUs, expected.servo.deadbandUs);
  EXPECT_EQ(actual.servo.fullSpeedOffsetUs, expected.servo.fullSpeedOffsetUs);
  EXPECT_EQ(actual.servo.maxSpeedDps, expected.servo.maxSpeedDps);
  EXPECT_EQ(actual.servo.lagTimeConstantUs, expected.servo.lagTimeConstantUs);
  EXPECT_EQ(actual.servo.speedNoiseDps, expected.servo.speedNoiseDps);
  EXPECT_EQ(actual.servo.feedbackJitterUs, expected.servo.feedbackJitterUs);
  EXPECT_EQ(actual.gearRatio, expected.gearRatio);
  EXPECT_EQ(actual.reversed, expected.reversed);
  EXPECT_EQ(actual.startDeg, expected.startDeg);
  EXPECT_EQ(actual.startShaftDeg, expected.startShaftDeg);
  EXPECT_EQ(actual.low.stopDeg, expected.low.stopDeg);
  EXPECT_EQ(actual.low.switchDeg, expected.low.switchDeg);
  EXPECT_EQ(actual.high.stopDeg, expected.high.stopDeg);
  EXPECT_EQ(actual.high.switchDeg, expected.high.switchDeg);
  EXPECT_EQ(actual.backlashDeg, expected.backlashDeg);
  EXPECT_EQ(actual.gearLoad, expected.gearLoad);
  EXPECT_EQ(actual.sagDps, expected.sagDps);
  EXPECT_EQ(actual.centerHolds, expected.centerHolds);
}

TEST(Scenario, DefaultsAreTheSimulatorsMount)
{
  const sim::Scenario_t scenario{sim::defaultScenario()};

  EXPECT_EQ(scenario.mount.axes.at(core::EL).startDeg, 45.0);
  EXPECT_EQ(scenario.mount.axes.at(core::EL).low.switchDeg, std::optional<double>{-7.0});
  EXPECT_EQ(scenario.mount.axes.at(core::EL).low.stopDeg, std::optional<double>{-10.0});
  EXPECT_EQ(scenario.mount.axes.at(core::EL).high.switchDeg, std::optional<double>{82.0});
  EXPECT_EQ(scenario.mount.axes.at(core::EL).high.stopDeg, std::optional<double>{85.0});
  EXPECT_EQ(scenario.mount.axes.at(core::EL).gearRatio, 6.0);
  EXPECT_EQ(scenario.mount.axes.at(core::AZ).gearRatio, 6.0);
  EXPECT_EQ(scenario.mount.axes.at(core::FOCUS).gearRatio, 1.0);
  EXPECT_EQ(scenario.mount.axes.at(core::FOCUS).low.switchDeg, std::optional<double>{-190.0});
  EXPECT_EQ(scenario.mount.axes.at(core::AZ).low.stopDeg, std::nullopt);
  EXPECT_EQ(scenario.imu.baseHeadingDeg, 20.0);
  EXPECT_EQ(scenario.gps.timeToFixUs, 5'000'000U);
  EXPECT_FALSE(scenario.gps.neverFix);
  EXPECT_EQ(scenario.camera.bestFocusDeg, 40.0);
  EXPECT_EQ(scenario.camera.blurPxPerDeg, 0.25);
  EXPECT_EQ(scenario.camera.noiseLevels, 0.0);
  EXPECT_TRUE(scenario.events.empty());
}

TEST(Scenario, AnEmptyFileKeepsTheDefaults)
{
  const sim::Scenario_t defaults{sim::defaultScenario()};
  const std::expected<sim::Scenario_t, sim::KeyValueError_t> scenario{
      scenarioFrom("# nothing but a comment\n\n")};
  if (!scenario)
  {
    FAIL() << scenario.error().what;
  }

  for (std::size_t axis{}; axis < core::AXIS_COUNT; ++axis)
  {
    expectSameAxis(scenario->mount.axes.at(axis), defaults.mount.axes.at(axis));
  }
  EXPECT_EQ(scenario->mount.seed, defaults.mount.seed);
  EXPECT_EQ(scenario->imu.baseHeadingDeg, defaults.imu.baseHeadingDeg);
  EXPECT_EQ(scenario->imu.field.totalUT, defaults.imu.field.totalUT);
  EXPECT_EQ(scenario->imu.magBiasUT.y, defaults.imu.magBiasUT.y);
  EXPECT_EQ(scenario->imu.accelNoiseG, defaults.imu.accelNoiseG);
  EXPECT_EQ(scenario->gps.latDeg, defaults.gps.latDeg);
  EXPECT_EQ(scenario->gps.timeToFixUs, defaults.gps.timeToFixUs);
  EXPECT_TRUE(scenario->events.empty());
}

TEST(Scenario, AxisSectionsOverrideTheirAxis)
{
  const std::expected<sim::Scenario_t, sim::KeyValueError_t> scenario{
      scenarioFrom("[mount]\nseed = 7\n"
                   "[el]\n"
                   "start_deg = 20\nstart_shaft_deg = 12.5\ngear_ratio = 3\nreversed = true\n"
                   "low_stop_deg = -5\nlow_switch_deg = none\nhigh_stop_deg = none\n"
                   "high_switch_deg = 85\nservo_center_us = 1500\nservo_deadband_us = 20\n"
                   "servo_full_speed_offset_us = 200\nservo_max_speed_dps = 600\n"
                   "servo_lag_us = 0\nservo_noise_dps = 0\nfeedback_jitter_us = 0\n"
                   "backlash_deg = 0.3\ngear_load = low\nsag_dps = 2\ncenter_holds = false\n"
                   "[focus]\nstart_deg = -170\n")};
  if (!scenario)
  {
    FAIL() << scenario.error().line << ": " << scenario.error().what;
  }

  const sim::AxisParams_t& el{scenario->mount.axes.at(core::EL)};
  EXPECT_EQ(scenario->mount.seed, 7U);
  EXPECT_EQ(el.startDeg, 20.0);
  EXPECT_EQ(el.startShaftDeg, 12.5);
  EXPECT_EQ(el.gearRatio, 3.0);
  EXPECT_TRUE(el.reversed);
  EXPECT_EQ(el.low.stopDeg, std::optional<double>{-5.0});
  EXPECT_EQ(el.low.switchDeg, std::nullopt);
  EXPECT_EQ(el.high.stopDeg, std::nullopt);
  EXPECT_EQ(el.high.switchDeg, std::optional<double>{85.0});
  EXPECT_EQ(el.servo.centerUs, 1500U);
  EXPECT_EQ(el.servo.deadbandUs, 20U);
  EXPECT_EQ(el.servo.fullSpeedOffsetUs, 200U);
  EXPECT_EQ(el.servo.maxSpeedDps, 600.0);
  EXPECT_EQ(el.servo.lagTimeConstantUs, 0U);
  EXPECT_EQ(el.servo.speedNoiseDps, 0.0);
  EXPECT_EQ(el.servo.feedbackJitterUs, 0U);
  EXPECT_EQ(el.backlashDeg, 0.3);
  EXPECT_EQ(el.gearLoad, sim::GearLoad::LOW);
  EXPECT_EQ(el.sagDps, 2.0);
  EXPECT_FALSE(el.centerHolds);
  EXPECT_EQ(scenario->mount.axes.at(core::FOCUS).startDeg, -170.0);
  // The other axes keep their defaults.
  expectSameAxis(scenario->mount.axes.at(core::AZ), sim::defaultScenario().mount.axes.at(core::AZ));
  EXPECT_EQ(scenario->mount.axes.at(core::FOCUS).low.switchDeg, std::optional<double>{-190.0});
}

TEST(Scenario, AnUnknownGearLoadIsAnError)
{
  const std::expected<sim::Scenario_t, sim::KeyValueError_t> scenario{
      scenarioFrom("[el]\ngear_load = down\n")};

  ASSERT_FALSE(scenario.has_value());
  EXPECT_EQ(scenario.error().line, 2U);
  EXPECT_THAT(scenario.error().what, HasSubstr("none, low or high"));
}

TEST(Scenario, ImuSectionOverridesTheImuAndTheBase)
{
  const std::expected<sim::Scenario_t, sim::KeyValueError_t> scenario{
      scenarioFrom("[imu]\nbase_heading_deg = 90\nbase_pitch_deg = 2\nbase_roll_deg = -1.5\n"
                   "field_ut = 48\ninclination_deg = 60\ndeclination_deg = -3\n"
                   "accel_bias_g = 0.01 -0.02 0\naccel_noise_g = 0\n"
                   "mag_bias_ut = 1  2\t3\nmag_noise_ut = 0.1\nsample_period_us = 10000\n"
                   "seed = 9\n")};
  if (!scenario)
  {
    FAIL() << scenario.error().line << ": " << scenario.error().what;
  }

  const sim::ImuParams_t& imu{scenario->imu};
  EXPECT_EQ(imu.baseHeadingDeg, 90.0);
  EXPECT_EQ(imu.basePitchDeg, 2.0);
  EXPECT_EQ(imu.baseRollDeg, -1.5);
  EXPECT_EQ(imu.field.totalUT, 48.0);
  EXPECT_EQ(imu.field.inclinationDeg, 60.0);
  EXPECT_EQ(imu.field.declinationDeg, -3.0);
  EXPECT_EQ(imu.accelBiasG.x, 0.01);
  EXPECT_EQ(imu.accelBiasG.y, -0.02);
  EXPECT_EQ(imu.accelBiasG.z, 0.0);
  EXPECT_EQ(imu.accelNoiseG, 0.0);
  EXPECT_EQ(imu.magBiasUT.x, 1.0);
  EXPECT_EQ(imu.magBiasUT.y, 2.0);
  EXPECT_EQ(imu.magBiasUT.z, 3.0);
  EXPECT_EQ(imu.magNoiseUT, 0.1);
  EXPECT_EQ(imu.samplePeriodUs, 10'000U);
  EXPECT_EQ(imu.seed, 9U);
}

TEST(Scenario, GpsSectionOverridesTheReceiver)
{
  const std::expected<sim::Scenario_t, sim::KeyValueError_t> scenario{
      scenarioFrom("[gps]\nlat_deg = -33.9\nlon_deg = 151.2\nalt_m = 40\ntime_to_fix_s = 2.5\n"
                   "never_fix = true\n")};
  if (!scenario)
  {
    FAIL() << scenario.error().line << ": " << scenario.error().what;
  }

  EXPECT_EQ(scenario->gps.latDeg, -33.9);
  EXPECT_EQ(scenario->gps.lonDeg, 151.2);
  EXPECT_EQ(scenario->gps.altM, 40.0);
  EXPECT_EQ(scenario->gps.timeToFixUs, 2'500'000U);
  EXPECT_TRUE(scenario->gps.neverFix);
}

TEST(Scenario, CameraSectionOverridesTheCamera)
{
  const std::expected<sim::Scenario_t, sim::KeyValueError_t> scenario{scenarioFrom(
      "[camera]\nbest_focus_deg = -55\nblur_px_per_deg = 0.5\nnoise_levels = 3\nseed = 7\n"
      "picture_width_deg = 0.5\npicture_rotation_deg = -30\nmirrored = false\n")};
  if (!scenario)
  {
    FAIL() << scenario.error().line << ": " << scenario.error().what;
  }

  EXPECT_EQ(scenario->camera.bestFocusDeg, -55.0);
  EXPECT_EQ(scenario->camera.blurPxPerDeg, 0.5);
  EXPECT_EQ(scenario->camera.noiseLevels, 3.0);
  EXPECT_EQ(scenario->camera.seed, 7U);
  EXPECT_EQ(scenario->camera.pictureWidthDeg, 0.5);
  EXPECT_EQ(scenario->camera.pictureRotationDeg, -30.0);
  EXPECT_FALSE(scenario->camera.mirrored);
  EXPECT_FALSE(scenarioFrom("[camera]\nblur_px_per_deg = -1\n"));
}

TEST(Scenario, EventsAreKeptInTimeOrder)
{
  const std::expected<sim::Scenario_t, sim::KeyValueError_t> scenario{
      scenarioFrom("[events]\nat = 3 feedback_lost el on\nat = 1.5 switch_stuck focus low "
                   "pressed\nat = 3 gps_fix off\n")};
  if (!scenario)
  {
    FAIL() << scenario.error().line << ": " << scenario.error().what;
  }

  ASSERT_EQ(scenario->events.size(), 3U);
  EXPECT_EQ(scenario->events.at(0).atUs, 1'500'000U);
  EXPECT_EQ(sim::simCommandText(scenario->events.at(0).command), "switch_stuck focus low pressed");
  EXPECT_EQ(scenario->events.at(1).atUs, 3'000'000U);
  EXPECT_EQ(sim::simCommandText(scenario->events.at(1).command), "feedback_lost el on");
  EXPECT_EQ(sim::simCommandText(scenario->events.at(2).command), "gps_fix off");
}

TEST(Scenario, RejectsWhatItDoesNotUnderstandWithTheLine)
{
  struct Case_t
  {
    std::string_view text; ///< The scenario file.
    std::size_t line;      ///< The line the error names.
    std::string_view what; ///< Part of the error.
  };
  for (const Case_t& c : {
           Case_t{.text = "[el]\nstart_deg = 1\nspeed = 3\n",
                  .line = 3,
                  .what = "unknown key: el.speed"},
           Case_t{.text = "[tilt]\nx = 1\n", .line = 2, .what = "unknown key: tilt.x"},
           Case_t{.text = "seed = 1\n", .line = 1, .what = "unknown key: seed"},
           Case_t{.text = "[el]\nstart_deg = high\n",
                  .line = 2,
                  .what = "el.start_deg: not a number: high"},
           Case_t{.text = "[el]\ngear_ratio = 0\n", .line = 2, .what = "not a number > 0"},
           Case_t{.text = "[el]\nreversed = yes\n", .line = 2, .what = "not true or false"},
           Case_t{.text = "[el]\nservo_center_us = -5\n", .line = 2, .what = "not a whole number"},
           Case_t{.text = "[mount]\nseed = 1.5\n", .line = 2, .what = "not a whole number"},
           Case_t{.text = "[imu]\nmag_bias_ut = 1 2\n", .line = 2, .what = "not three numbers"},
           Case_t{.text = "[imu]\nmag_bias_ut = 1 2 3 4\n", .line = 2, .what = "not three numbers"},
           Case_t{
               .text = "[gps]\ntime_to_fix_s = -1\n", .line = 2, .what = "not a number of seconds"},
           Case_t{.text = "[events]\nat = soon gps_fix off\n",
                  .line = 2,
                  .what = "not a number of seconds"},
           Case_t{.text = "[events]\nat = 2\n",
                  .line = 2,
                  .what = "expected at = <seconds> <command>"},
           Case_t{
               .text = "[events]\nat = 2 explode\n", .line = 2, .what = "unknown command: explode"},
           Case_t{.text = "[events]\nwhen = 2 gps_fix off\n",
                  .line = 2,
                  .what = "unknown key: events.when"},
       })
  {
    const std::expected<sim::Scenario_t, sim::KeyValueError_t> scenario{scenarioFrom(c.text)};
    if (scenario)
    {
      ADD_FAILURE() << "accepted: " << c.text;
      continue;
    }
    EXPECT_EQ(scenario.error().line, c.line) << c.text;
    EXPECT_THAT(scenario.error().what, HasSubstr(std::string{c.what})) << c.text;
  }
}

} // namespace
