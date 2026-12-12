/// @file
/// Config merge, validation, wire conversion, and which changes need a reboot.

#include "config_sample.hpp"
#include "core/axis_id.hpp"
#include "core/config/config.hpp"
#include "proto/config.pb.h"

#include <gtest/gtest.h>
#include <pb_encode.h>

#include <array>
#include <cstddef>
#include <limits>
#include <span>
#include <string_view>
#include <vector>

namespace
{

/// An empty change: no field present.
starfinder_Config noChanges()
{
  return starfinder_Config_init_zero;
}

/// Encode a config; empty on failure.
///
/// @param[in] config the config.
///
/// @return the encoded bytes.
std::vector<pb_byte_t> encoded(const starfinder_Config& config)
{
  std::array<pb_byte_t, starfinder_Config_size> buffer{};
  pb_ostream_t stream{pb_ostream_from_buffer(buffer.data(), buffer.size())};
  if (!pb_encode(&stream, starfinder_Config_fields, &config))
  {
    return {};
  }
  const std::span<const pb_byte_t> written{std::span{buffer}.first(stream.bytes_written)};
  return {written.begin(), written.end()};
}

/// The field path a merge was rejected with, or empty if it was accepted.
///
/// @param[in] changes the change.
///
/// @return the path.
std::string_view rejectedPath(const starfinder_Config& changes)
{
  static core::FieldPath path{};
  const auto result{core::mergeConfig(test::validConfig(), changes)};
  if (result)
  {
    return {};
  }
  path = result.error();
  return path.data();
}

TEST(Config, DefaultsAreValid)
{
  EXPECT_TRUE(core::validateConfig(test::validConfig()).has_value());
}

TEST(Config, WireRoundTripKeepsEveryValue)
{
  const auto result{core::mergeConfig(test::otherConfig(), core::toWire(test::validConfig()))};
  ASSERT_TRUE(result.has_value());
  const std::vector<pb_byte_t> expected{encoded(core::toWire(test::validConfig()))};
  ASSERT_FALSE(expected.empty());
  EXPECT_EQ(encoded(core::toWire(*result)), expected);
}

TEST(Config, ToWireMarksEveryFieldPresent)
{
  // cppcheck-suppress ignoredReturnValue ; false positive: it initializes `wire`.
  const starfinder_Config wire{core::toWire(test::validConfig())};
  EXPECT_TRUE(wire.has_az);
  EXPECT_TRUE(wire.az.has_feedback);
  EXPECT_TRUE(wire.az.pid.has_kp);
  EXPECT_TRUE(wire.network.has_link_silence_timeout_us);
}

TEST(Config, EmptyChangesKeepTheBase)
{
  const auto result{core::mergeConfig(test::otherConfig(), noChanges())};
  ASSERT_TRUE(result.has_value());
  EXPECT_EQ(encoded(core::toWire(*result)), encoded(core::toWire(test::otherConfig())));
}

TEST(Config, PartialChangeTouchesOnlyItsField)
{
  starfinder_Config changes{noChanges()};
  changes.has_el = true;
  changes.el.has_pid = true;
  changes.el.pid.has_kp = true;
  changes.el.pid.kp = 0.02;
  const auto result{core::mergeConfig(test::validConfig(), changes)};
  ASSERT_TRUE(result.has_value());
  EXPECT_DOUBLE_EQ(result->control.axes[core::EL].pid.kP, 0.02);
  EXPECT_DOUBLE_EQ(result->control.axes[core::AZ].pid.kP, 0.01);
}

/// A change setting `az.pid.kp`.
starfinder_Config azKp(double kp)
{
  starfinder_Config changes{noChanges()};
  changes.has_az = true;
  changes.az.has_pid = true;
  changes.az.pid.has_kp = true;
  changes.az.pid.kp = kp;
  return changes;
}

TEST(Config, RejectsBelowAndAboveEachBound)
{
  EXPECT_EQ(rejectedPath(azKp(-0.1)), "az.pid.kp");
  EXPECT_EQ(rejectedPath(azKp(1.1)), "az.pid.kp");

  starfinder_Config horizon{noChanges()};
  horizon.has_supervisor = true;
  horizon.supervisor.has_horizon_limit_deg = true;
  horizon.supervisor.horizon_limit_deg = -1.0;
  EXPECT_EQ(rejectedPath(horizon), "supervisor.horizon_limit_deg");

  starfinder_Config rate{noChanges()};
  rate.has_network = true;
  rate.network.has_telemetry_rate_hz = true;
  rate.network.telemetry_rate_hz = 51.0F;
  EXPECT_EQ(rejectedPath(rate), "network.telemetry_rate_hz");
}

TEST(Config, RejectsNonFinite)
{
  starfinder_Config kd{noChanges()};
  kd.has_az = true;
  kd.az.has_pid = true;
  kd.az.pid.has_kd = true;
  kd.az.pid.kd = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(rejectedPath(kd), "az.pid.kd");

  starfinder_Config gravity{noChanges()};
  gravity.has_imu = true;
  gravity.imu.has_gravity_tolerance_g = true;
  gravity.imu.gravity_tolerance_g = std::numeric_limits<double>::infinity();
  EXPECT_EQ(rejectedPath(gravity), "imu.gravity_tolerance_g");
}

TEST(Config, CapsCannotBeLoosened)
{
  starfinder_Config changes{noChanges()};
  changes.has_az = true;
  changes.az.has_max_rate_dps = true;
  changes.az.max_rate_dps = 181.0;
  EXPECT_EQ(rejectedPath(changes), "az.max_rate_dps");
}

TEST(Config, FirstBadFieldIsReported)
{
  starfinder_Config changes{noChanges()};
  changes.has_el = true;
  changes.el.has_pid = true;
  changes.el.pid.has_kp = true;
  changes.el.pid.kp = 2.0;
  changes.has_az = true;
  changes.az.has_output = true;
  changes.az.output.has_center_us = true;
  changes.az.output.center_us = 1300;
  EXPECT_EQ(rejectedPath(changes), "az.output.center_us");
}

TEST(Config, OneBadFieldRejectsTheWholeChange)
{
  const core::Config_t base{test::validConfig()};
  starfinder_Config changes{azKp(0.02)};
  changes.az.pid.has_kd = true;
  changes.az.pid.kd = 1.0;
  EXPECT_FALSE(core::mergeConfig(base, changes).has_value());
  EXPECT_DOUBLE_EQ(base.control.axes[core::AZ].pid.kP, 0.01);
}

TEST(Config, HoldBandAboveSettleToleranceIsRejected)
{
  starfinder_Config changes{noChanges()};
  changes.has_az = true;
  changes.az.has_hold_band_deg = true;
  changes.az.hold_band_deg = 5.0;
  EXPECT_EQ(rejectedPath(changes), "az.settle_tolerance_deg");
}

TEST(Config, DutyMaxMustExceedDutyMin)
{
  // The duty bounds (0.01–0.10, 0.90–0.99) do not overlap today, so duty_max's own bound
  // catches this first; the rule names the same field, and is kept for when the bounds change.
  starfinder_Config changes{noChanges()};
  changes.has_focus = true;
  changes.focus.has_feedback = true;
  changes.focus.feedback.has_duty_max = true;
  changes.focus.feedback.duty_max = test::validConfig().control.axes[core::FOCUS].feedback.dutyMin;
  EXPECT_EQ(rejectedPath(changes), "focus.feedback.duty_max");
}

TEST(Config, PulseRangeStaysInsideTheServoLimits)
{
  // Within today's bounds (center 1400–1600, offset ≤ 400) the pulse range cannot leave
  // 1000–2000 µs; the rule is kept for when the bounds change.
  core::Config_t high{test::validConfig()};
  high.control.axes[core::AZ].output.centerUs = 1600;
  high.control.axes[core::AZ].output.maxOffsetUs = 400;
  EXPECT_TRUE(core::validateConfig(high).has_value());

  core::Config_t low{test::validConfig()};
  low.control.axes[core::AZ].output.centerUs = 1400;
  low.control.axes[core::AZ].output.maxOffsetUs = 400;
  EXPECT_TRUE(core::validateConfig(low).has_value());
}

TEST(Config, LongestPathFits)
{
  starfinder_Config changes{noChanges()};
  changes.has_supervisor = true;
  changes.supervisor.has_imu_implausible_timeout_us = true;
  changes.supervisor.imu_implausible_timeout_us = 0;
  EXPECT_EQ(rejectedPath(changes), "supervisor.imu_implausible_timeout_us");
}

TEST(Config, ReversedAndGearRatioNeedAReboot)
{
  core::Config_t reversed{test::validConfig()};
  reversed.control.axes[core::EL].reversed = true;
  EXPECT_TRUE(core::needsReboot(test::validConfig(), reversed));

  core::Config_t geared{test::validConfig()};
  geared.control.axes[core::FOCUS].gearRatio = 2.0;
  EXPECT_TRUE(core::needsReboot(test::validConfig(), geared));
}

TEST(Config, NetworkValuesNeedAReboot)
{
  core::Config_t next{test::validConfig()};
  next.network.telemetryRateHz = 20.0F;
  EXPECT_TRUE(core::needsReboot(test::validConfig(), next));
}

TEST(Config, GainsDoNotNeedAReboot)
{
  core::Config_t next{test::validConfig()};
  next.control.axes[core::AZ].pid.kP = 0.02;
  EXPECT_FALSE(core::needsReboot(test::validConfig(), next));
}

} // namespace
