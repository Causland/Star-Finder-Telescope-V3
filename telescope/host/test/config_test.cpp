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
#include <cstdint>
#include <limits>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <variant>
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
///
/// @param[in] kp the gain.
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

TEST(Config, StaleTimeoutsStayAboveTheSaveStall)
{
  core::Config_t feedback{test::validConfig()};
  feedback.control.axes.at(core::AZ).feedback.staleTimeoutUs = 60'000;
  EXPECT_TRUE(core::validateConfig(feedback).has_value());
  feedback.control.axes.at(core::AZ).feedback.staleTimeoutUs = 59'999;
  EXPECT_EQ(std::string_view{core::validateConfig(feedback).error_or(core::FieldPath{}).data()},
            "az.feedback.stale_timeout_us");

  core::Config_t imu{test::validConfig()};
  imu.control.imu.staleTimeoutUs = 60'000;
  EXPECT_TRUE(core::validateConfig(imu).has_value());
  imu.control.imu.staleTimeoutUs = 59'999;
  EXPECT_EQ(std::string_view{core::validateConfig(imu).error_or(core::FieldPath{}).data()},
            "imu.stale_timeout_us");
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

TEST(Config, MissingLogForwarderSectionKeepsTheDefaults)
{
  EXPECT_EQ(test::validConfig().logForwarder.minLevel, starfinder_LogLevel_LOG_LEVEL_INFO);
  EXPECT_EQ(test::validConfig().logForwarder.linesPerStep, 16U);
  const auto merged{core::mergeConfig(test::validConfig(), noChanges())};
  ASSERT_TRUE(merged.has_value());
  EXPECT_EQ(merged->logForwarder.minLevel, starfinder_LogLevel_LOG_LEVEL_INFO);
  EXPECT_EQ(merged->logForwarder.linesPerStep, 16U);
  EXPECT_EQ(core::toCoreLevel(merged->logForwarder.minLevel), core::LogLevel::INFO);
}

/// A change setting the log forwarder's lines per step.
///
/// @param[in] lines the number of lines.
starfinder_Config linesPerStep(uint32_t lines)
{
  starfinder_Config changes{noChanges()};
  changes.has_log_forwarder = true;
  changes.log_forwarder.has_lines_per_step = true;
  changes.log_forwarder.lines_per_step = lines;
  return changes;
}

TEST(Config, LinesPerStepIsOneToSixtyFour)
{
  EXPECT_EQ(rejectedPath(linesPerStep(0)), "log_forwarder.lines_per_step");
  EXPECT_EQ(rejectedPath(linesPerStep(65)), "log_forwarder.lines_per_step");
  EXPECT_EQ(rejectedPath(linesPerStep(1)), "");
  EXPECT_EQ(rejectedPath(linesPerStep(64)), "");
}

TEST(Config, MinLevelMustBeARealLevel)
{
  starfinder_Config changes{noChanges()};
  changes.has_log_forwarder = true;
  changes.log_forwarder.has_min_level = true;
  changes.log_forwarder.min_level = starfinder_LogLevel_LOG_LEVEL_UNSPECIFIED;
  EXPECT_EQ(rejectedPath(changes), "log_forwarder.min_level");
  changes.log_forwarder.min_level = static_cast<starfinder_LogLevel>(6);
  EXPECT_EQ(rejectedPath(changes), "log_forwarder.min_level");
  changes.log_forwarder.min_level = starfinder_LogLevel_LOG_LEVEL_VERBOSE;
  EXPECT_EQ(rejectedPath(changes), "");
}

TEST(Config, MinLevelMapsToTheCoreLevelsAndNeedsAReboot)
{
  EXPECT_EQ(core::toCoreLevel(starfinder_LogLevel_LOG_LEVEL_ERROR), core::LogLevel::ERROR);
  EXPECT_EQ(core::toCoreLevel(starfinder_LogLevel_LOG_LEVEL_WARN), core::LogLevel::WARN);
  EXPECT_EQ(core::toCoreLevel(starfinder_LogLevel_LOG_LEVEL_INFO), core::LogLevel::INFO);
  EXPECT_EQ(core::toCoreLevel(starfinder_LogLevel_LOG_LEVEL_DEBUG), core::LogLevel::DEBUG);
  EXPECT_EQ(core::toCoreLevel(starfinder_LogLevel_LOG_LEVEL_VERBOSE), core::LogLevel::VERBOSE);

  core::Config_t next{test::validConfig()};
  next.logForwarder.minLevel = starfinder_LogLevel_LOG_LEVEL_DEBUG;
  EXPECT_TRUE(core::needsReboot(test::validConfig(), next));
  // cppcheck-suppress ignoredReturnValue ; false positive: it initializes `wire`.
  const starfinder_Config wire{core::toWire(next)};
  EXPECT_TRUE(wire.has_log_forwarder);
  EXPECT_TRUE(wire.log_forwarder.has_min_level);
  EXPECT_EQ(wire.log_forwarder.min_level, starfinder_LogLevel_LOG_LEVEL_DEBUG);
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

// --- Every field, against a table written independently of the one under test ---

/// A value in either form of the config.
using FieldRef = std::variant<double*, float*, uint32_t*, uint64_t*, bool*>;

/// What one field must do.
struct Expected
{
  std::string_view path;                               ///< Path, without an axis prefix.
  double min{};                                        ///< Smallest valid value.
  double max{};                                        ///< Largest valid value.
  bool atBoot{};                                       ///< Applies only at the next boot.
  FieldRef (*value)(core::Config_t&, std::size_t){};   ///< The field in the struct.
  FieldRef (*wire)(starfinder_Config&, std::size_t){}; ///< The field in the message.
};

/// One axis's message.
///
/// @param[in] wire the configuration message.
/// @param[in] axis the axis's index.
// cppcheck-suppress constParameterReference ; false positive: returned as a mutable reference.
starfinder_AxisConfig& wireAxis(starfinder_Config& wire, std::size_t axis)
{
  if (axis == core::AZ)
  {
    return wire.az;
  }
  return axis == core::EL ? wire.el : wire.focus;
}

/// Read a field as a double.
///
/// @param[in] field the field.
double read(const FieldRef& field)
{
  return std::visit([](const auto* value) { return static_cast<double>(*value); }, field);
}

/// Write a field from a double.
///
/// @param[in] field the field; what it refers to is set.
/// @param[in] value the value.
void write(const FieldRef& field, double value)
{
  std::visit([value](auto* target)
             { *target = static_cast<std::remove_pointer_t<decltype(target)>>(value); }, field);
}

/// Whether a field is an unsigned integer or a flag, which cannot go below zero.
///
/// @param[in] field the field.
bool isUnsigned(const FieldRef& field)
{
  return !std::holds_alternative<double*>(field) && !std::holds_alternative<float*>(field);
}

constexpr auto AXIS_FIELDS{std::to_array<Expected>({
    {.path = "feedback.duty_min",
     .min = 0.01,
     .max = 0.10,
     .atBoot = true,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.axes.at(a).feedback.dutyMin; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).feedback.duty_min; }},
    {.path = "feedback.duty_max",
     .min = 0.90,
     .max = 0.99,
     .atBoot = true,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.axes.at(a).feedback.dutyMax; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).feedback.duty_max; }},
    {.path = "feedback.period_min_us",
     .min = 500,
     .max = 1100,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.axes.at(a).feedback.periodMinUs; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).feedback.period_min_us; }},
    {.path = "feedback.period_max_us",
     .min = 1100,
     .max = 2000,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.axes.at(a).feedback.periodMaxUs; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).feedback.period_max_us; }},
    {.path = "feedback.stale_timeout_us",
     .min = 60'000,
     .max = 100'000,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.axes.at(a).feedback.staleTimeoutUs; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).feedback.stale_timeout_us; }},
    {.path = "feedback.max_shaft_speed_dps",
     .min = 100,
     .max = 1500,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.axes.at(a).feedback.maxShaftSpeedDps; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).feedback.max_shaft_speed_dps; }},
    {.path = "pid.kp",
     .min = 0,
     .max = 1,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.axes.at(a).pid.kP; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).pid.kp; }},
    {.path = "pid.ki",
     .min = 0,
     .max = 1,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.axes.at(a).pid.kI; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).pid.ki; }},
    {.path = "pid.kd",
     .min = 0,
     .max = 0.1,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.axes.at(a).pid.kD; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).pid.kd; }},
    {.path = "pid.integral_limit",
     .min = 0,
     .max = 1,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.axes.at(a).pid.integralLimit; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).pid.integral_limit; }},
    {.path = "pid.derivative_filter_us",
     .min = 0,
     .max = 1'000'000,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.axes.at(a).pid.derivativeFilterUs; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).pid.derivative_filter_us; }},
    {.path = "output.center_us",
     .min = 1400,
     .max = 1600,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.axes.at(a).output.centerUs; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).output.center_us; }},
    {.path = "output.deadband_us",
     .min = 0,
     .max = 100,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.axes.at(a).output.deadbandUs; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).output.deadband_us; }},
    {.path = "output.max_offset_us",
     .min = 50,
     .max = 400,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.axes.at(a).output.maxOffsetUs; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).output.max_offset_us; }},
    {.path = "output.min_speed_dps",
     .min = 0,
     .max = 200,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.axes.at(a).output.minSpeedDps; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).output.min_speed_dps; }},
    {.path = "output.max_speed_dps",
     .min = 1,
     .max = 1000,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.axes.at(a).output.maxSpeedDps; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).output.max_speed_dps; }},
    {.path = "gear_ratio",
     .min = 0.01,
     .max = 1000,
     .atBoot = true,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.axes.at(a).gearRatio; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).gear_ratio; }},
    {.path = "reversed",
     .min = 0,
     .max = 1,
     .atBoot = true,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.axes.at(a).reversed; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).reversed; }},
    {.path = "hold_band_deg",
     .min = 0,
     .max = 10,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.axes.at(a).holdBandDeg; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).hold_band_deg; }},
    {.path = "settle_tolerance_deg",
     .min = 0,
     .max = 10,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.shapers.at(a).settleToleranceDeg; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).settle_tolerance_deg; }},
    {.path = "max_rate_dps",
     .min = 1,
     .max = 180,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.supervisor.caps.at(a).maxRateDps; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).max_rate_dps; }},
    {.path = "max_accel_dps2",
     .min = 1,
     .max = 360,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t a) -> FieldRef
     { return &c.control.supervisor.caps.at(a).maxAccelDps2; },
     .wire = [](starfinder_Config& w, std::size_t a) -> FieldRef
     { return &wireAxis(w, a).max_accel_dps2; }},
})};

constexpr auto GLOBAL_FIELDS{std::to_array<Expected>({
    {.path = "supervisor.horizon_limit_deg",
     .min = 0,
     .max = 45,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t /*axis*/) -> FieldRef
     { return &c.control.supervisor.horizonLimitDeg; },
     .wire = [](starfinder_Config& w, std::size_t /*axis*/) -> FieldRef
     { return &w.supervisor.horizon_limit_deg; }},
    {.path = "supervisor.horizon_hysteresis_deg",
     .min = 0.5,
     .max = 10,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t /*axis*/) -> FieldRef
     { return &c.control.supervisor.horizonHysteresisDeg; },
     .wire = [](starfinder_Config& w, std::size_t /*axis*/) -> FieldRef
     { return &w.supervisor.horizon_hysteresis_deg; }},
    {.path = "supervisor.imu_implausible_timeout_us",
     .min = 100'000,
     .max = 2'000'000,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t /*axis*/) -> FieldRef
     { return &c.control.supervisor.imuImplausibleTimeoutUs; },
     .wire = [](starfinder_Config& w, std::size_t /*axis*/) -> FieldRef
     { return &w.supervisor.imu_implausible_timeout_us; }},
    {.path = "supervisor.settle_timeout_us",
     .min = 1'000'000,
     .max = 30'000'000,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t /*axis*/) -> FieldRef
     { return &c.control.supervisor.settleTimeoutUs; },
     .wire = [](starfinder_Config& w, std::size_t /*axis*/) -> FieldRef
     { return &w.supervisor.settle_timeout_us; }},
    {.path = "imu.gravity_tolerance_g",
     .min = 0.02,
     .max = 0.3,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t /*axis*/) -> FieldRef
     { return &c.control.imu.gravityToleranceG; },
     .wire = [](starfinder_Config& w, std::size_t /*axis*/) -> FieldRef
     { return &w.imu.gravity_tolerance_g; }},
    {.path = "imu.filter_time_constant_us",
     .min = 0,
     .max = 2'000'000,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t /*axis*/) -> FieldRef
     { return &c.control.imu.filterTimeConstantUs; },
     .wire = [](starfinder_Config& w, std::size_t /*axis*/) -> FieldRef
     { return &w.imu.filter_time_constant_us; }},
    {.path = "imu.stale_timeout_us",
     .min = 60'000,
     .max = 1'000'000,
     .atBoot = false,
     .value = [](core::Config_t& c, std::size_t /*axis*/) -> FieldRef
     { return &c.control.imu.staleTimeoutUs; },
     .wire = [](starfinder_Config& w, std::size_t /*axis*/) -> FieldRef
     { return &w.imu.stale_timeout_us; }},
    {.path = "network.telemetry_rate_hz",
     .min = 1,
     .max = 50,
     .atBoot = true,
     .value = [](core::Config_t& c, std::size_t /*axis*/) -> FieldRef
     { return &c.network.telemetryRateHz; },
     .wire = [](starfinder_Config& w, std::size_t /*axis*/) -> FieldRef
     { return &w.network.telemetry_rate_hz; }},
    {.path = "network.link_silence_timeout_us",
     .min = 1'000'000,
     .max = 10'000'000,
     .atBoot = true,
     .value = [](core::Config_t& c, std::size_t /*axis*/) -> FieldRef
     { return &c.network.linkSilenceTimeoutUs; },
     .wire = [](starfinder_Config& w, std::size_t /*axis*/) -> FieldRef
     { return &w.network.link_silence_timeout_us; }},
    {.path = "gps.stale_timeout_us",
     .min = 2'000'000,
     .max = 60'000'000,
     .atBoot = true,
     .value = [](core::Config_t& c, std::size_t /*axis*/) -> FieldRef
     { return &c.gps.staleTimeoutUs; },
     .wire = [](starfinder_Config& w, std::size_t /*axis*/) -> FieldRef
     { return &w.gps.stale_timeout_us; }},
    {.path = "log_forwarder.lines_per_step",
     .min = 1,
     .max = 64,
     .atBoot = true,
     .value = [](core::Config_t& c, std::size_t /*axis*/) -> FieldRef
     { return &c.logForwarder.linesPerStep; },
     .wire = [](starfinder_Config& w, std::size_t /*axis*/) -> FieldRef
     { return &w.log_forwarder.lines_per_step; }},
})};

/// A config in which any one field can take either of its bounds without breaking a rule.
core::Config_t roomyConfig()
{
  core::Config_t config{test::validConfig()};
  for (std::size_t a{}; a < core::AXIS_COUNT; ++a)
  {
    config.control.axes.at(a).holdBandDeg = 0.0;
    config.control.axes.at(a).output.minSpeedDps = 0.0;
    config.control.axes.at(a).output.deadbandUs = 0;
    config.control.shapers.at(a).settleToleranceDeg = 10.0;
  }
  return config;
}

/// Check one field's bounds, wire mapping, and boot flag.
///
/// @param[in] field the field and its bounds.
/// @param[in] axis the axis's index.
/// @param[in] path the path a rejection must name.
void expectField(const Expected& field, std::size_t axis, const std::string& path)
{
  SCOPED_TRACE(path);
  const core::Config_t base{roomyConfig()};
  const auto with{[&](double value)
                  {
                    core::Config_t config{base};
                    // False positive: `field` refers to an element of a constant table.
                    // NOLINTNEXTLINE(clang-analyzer-core.NullDereference)
                    write(field.value(config, axis), value);
                    return config;
                  }};
  const auto rejection{
      [](const core::Config_t& config)
      { return std::string{core::validateConfig(config).error_or(core::FieldPath{}).data()}; }};
  EXPECT_EQ(rejection(with(field.min)), "");
  EXPECT_EQ(rejection(with(field.max)), "");

  core::Config_t probe{base};
  const FieldRef type{field.value(probe, axis)};
  if (!std::holds_alternative<bool*>(type))
  {
    const double step{isUnsigned(type) ? 1.0 : 1e-3};
    EXPECT_EQ(rejection(with(field.max + step)), path);
    if (!isUnsigned(type) || field.min > 0.0)
    {
      EXPECT_EQ(rejection(with(field.min - step)), path);
    }
  }

  // Pick the bound the base does not already hold, so a change is always visible.
  const double changed{read(type) == field.max ? field.min : field.max};
  const core::Config_t next{with(changed)};
  // cppcheck-suppress ignoredReturnValue ; false positive: it initializes `wire`.
  starfinder_Config wire{core::toWire(next)};
  EXPECT_EQ(read(field.wire(wire, axis)), read(field.value(probe = next, axis)));
  auto merged{core::mergeConfig(base, wire)};
  ASSERT_TRUE(merged.has_value());
  EXPECT_EQ(read(field.value(*merged, axis)), read(field.value(probe = next, axis)));
  EXPECT_EQ(core::needsReboot(base, next), field.atBoot);
}

TEST(Config, EveryFieldHasItsBoundsMappingAndBootFlag)
{
  constexpr std::array<std::string_view, core::AXIS_COUNT> NAMES{"az", "el", "focus"};
  for (std::size_t a{}; a < core::AXIS_COUNT; ++a)
  {
    for (const Expected& field : AXIS_FIELDS)
    {
      expectField(field, a, std::string{NAMES.at(a)} + "." + std::string{field.path});
    }
  }
  for (const Expected& field : GLOBAL_FIELDS)
  {
    expectField(field, 0, std::string{field.path});
  }
}

TEST(Config, PeriodAndSpeedRangesMustNotBeInverted)
{
  core::Config_t period{test::validConfig()};
  period.control.axes.at(core::EL).feedback.periodMinUs = 1100;
  period.control.axes.at(core::EL).feedback.periodMaxUs = 1100;
  EXPECT_EQ(std::string_view{core::validateConfig(period).error_or(core::FieldPath{}).data()},
            "el.feedback.period_max_us");

  core::Config_t speed{test::validConfig()};
  speed.control.axes.at(core::EL).output.maxSpeedDps = 40.0;
  EXPECT_EQ(std::string_view{core::validateConfig(speed).error_or(core::FieldPath{}).data()},
            "el.output.max_speed_dps");
}

TEST(Config, MaxOffsetMustExceedTheDeadband)
{
  core::Config_t config{test::validConfig()};
  config.control.axes.at(core::AZ).output.deadbandUs = 60;
  config.control.axes.at(core::AZ).output.maxOffsetUs = 60;
  EXPECT_EQ(std::string_view{core::validateConfig(config).error_or(core::FieldPath{}).data()},
            "az.output.max_offset_us");
  config.control.axes.at(core::AZ).output.maxOffsetUs = 61;
  EXPECT_TRUE(core::validateConfig(config).has_value());
}

} // namespace
