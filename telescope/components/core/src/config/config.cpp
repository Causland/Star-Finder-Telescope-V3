/// @file
/// The parameter table: every tunable value's field path, hard bounds, and whether it applies
/// live or at the next boot; merge, validation, and wire conversion iterate it.

#include "core/config/config.hpp"

#include "core/axis_id.hpp"
#include "core/telemetry/telemetry.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>
#include <tuple>
#include <type_traits>

namespace core
{
namespace
{

/// When a changed value takes effect.
enum class Applies : uint8_t
{
  LIVE,    ///< At the tick that accepts the change.
  AT_BOOT, ///< At the next boot; until then the running value stays.
};

/// One row of the parameter table.
template <typename T, typename Value, typename Wire>
struct Param
{
  std::string_view name; ///< Field path; per-axis rows omit the axis prefix.
  T min{};               ///< Smallest valid value, inclusive.
  T max{};               ///< Largest valid value, inclusive.
  Applies applies{};     ///< When a change takes effect.
  Value value;           ///< `value(config, axis)`: the value in a `Config_t`.
  Wire wire;             ///< `wire(message, axis)`: the field's presence flag and value.
};

/// Make a row.
///
/// @param[in] name the field path, without an axis prefix.
/// @param[in] min the smallest valid value.
/// @param[in] max the largest valid value.
/// @param[in] applies when a change takes effect.
/// @param[in] value where the value lives, from `ofAxis`, `ofShaper`, `ofCaps`, `ofControl` or
/// `ofConfig`.
/// @param[in] wire where the field lives on the wire, from `axisField` or `field`.
///
/// @return the row.
template <typename T, typename Value, typename Wire>
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): in order, as the table reads.
consteval auto row(std::string_view name, T min, T max, Applies applies, Value value, Wire wire)
{
  return Param<T, Value, Wire>{
      .name = name, .min = min, .max = max, .applies = applies, .value = value, .wire = wire};
}

/// The wire message of one axis.
///
/// @param[in] wire the configuration message, const or not.
/// @param[in] axis the axis's index.
///
/// @return its `AxisConfig`.
template <typename WireConfig>
auto& wireAxis(WireConfig& wire, std::size_t axis)
{
  switch (axis)
  {
  case AZ:
    return wire.az;
  case EL:
    return wire.el;
  default:
    return wire.focus;
  }
}

/// Field-path prefix of each axis, indexed by `AxisId`.
constexpr std::array<std::string_view, AXIS_COUNT> AXIS_NAMES{"az", "el", "focus"};

/// Shortest and longest servo pulse widths, in µs.
constexpr int64_t SERVO_MIN_PULSE_US{1000};
constexpr int64_t SERVO_MAX_PULSE_US{2000};

/// @name Where a value lives in `Config_t`
/// Each makes an accessor from member pointers, applied in order; it works on const and
/// non-const configurations.
/// @{

// merge calls these on a non-const configuration, which cppcheck does not see.
// cppcheck-suppress-begin constParameterReference

/// @param[in] member the member of `AxisConfig_t`.
consteval auto ofAxis(auto member)
{
  return [=](auto& config, std::size_t axis) -> auto&
  {
    return config.control.axes.at(axis).*member;
  };
}

/// @param[in] section the section of `AxisConfig_t`.
/// @param[in] member the member of the section.
consteval auto ofAxis(auto section, auto member)
{
  return [=](auto& config, std::size_t axis) -> auto&
  {
    return config.control.axes.at(axis).*section.*member;
  };
}

/// @param[in] member the member of `ShaperConfig_t`.
consteval auto ofShaper(auto member)
{
  return [=](auto& config, std::size_t axis) -> auto&
  {
    return config.control.shapers.at(axis).*member;
  };
}

/// @param[in] member the member of `AxisCaps_t`.
consteval auto ofCaps(auto member)
{
  return [=](auto& config, std::size_t axis) -> auto&
  {
    return config.control.supervisor.caps.at(axis).*member;
  };
}

/// @param[in] section the section of `ControlLoopConfig_t`.
/// @param[in] member the member of the section.
consteval auto ofControl(auto section, auto member)
{
  return [=](auto& config, std::size_t /*axis*/) -> auto&
  {
    return config.control.*section.*member;
  };
}

/// @param[in] section the section of `Config_t`.
/// @param[in] member the member of the section.
consteval auto ofConfig(auto section, auto member)
{
  return [=](auto& config, std::size_t /*axis*/) -> auto&
  {
    return config.*section.*member;
  };
}
// cppcheck-suppress-end constParameterReference
/// @}

/// @name Where a field lives in `starfinder_Config`
/// Each makes an accessor that ties the field's presence flag and value.
/// @{

/// @param[in] has the presence flag in `starfinder_AxisConfig`.
/// @param[in] value the value in it.
consteval auto axisField(auto has, auto value)
{
  return [=](auto& wire, std::size_t axis)
  {
    auto& message{wireAxis(wire, axis)};
    return std::tie(message.*has, message.*value);
  };
}

/// @param[in] section the section of `starfinder_AxisConfig`.
/// @param[in] has the presence flag in the section.
/// @param[in] value the value in the section.
consteval auto axisField(auto section, auto has, auto value)
{
  return [=](auto& wire, std::size_t axis)
  {
    auto& message{wireAxis(wire, axis).*section};
    return std::tie(message.*has, message.*value);
  };
}

/// @param[in] section the section of `starfinder_Config`.
/// @param[in] has the presence flag in the section.
/// @param[in] value the value in the section.
consteval auto field(auto section, auto has, auto value)
{
  return [=](auto& wire, std::size_t /*axis*/)
  {
    auto& message{wire.*section};
    return std::tie(message.*has, message.*value);
  };
}
/// @}

// The rows of one axis, in the wire message's field order. Run once per axis.
// Supervisor caps and the shaper tolerance are per axis on the wire, as a person tunes them.
constexpr std::tuple AXIS_PARAMS{
    row("feedback.duty_min", 0.01, 0.10, Applies::AT_BOOT,
        ofAxis(&AxisConfig_t::feedback, &ShaftUnwrapperConfig_t::dutyMin),
        axisField(&starfinder_AxisConfig::feedback, &starfinder_FeedbackConfig::has_duty_min,
                  &starfinder_FeedbackConfig::duty_min)),
    row("feedback.duty_max", 0.90, 0.99, Applies::AT_BOOT,
        ofAxis(&AxisConfig_t::feedback, &ShaftUnwrapperConfig_t::dutyMax),
        axisField(&starfinder_AxisConfig::feedback, &starfinder_FeedbackConfig::has_duty_max,
                  &starfinder_FeedbackConfig::duty_max)),
    row("feedback.period_min_us", uint32_t{500}, uint32_t{1100}, Applies::LIVE,
        ofAxis(&AxisConfig_t::feedback, &ShaftUnwrapperConfig_t::periodMinUs),
        axisField(&starfinder_AxisConfig::feedback, &starfinder_FeedbackConfig::has_period_min_us,
                  &starfinder_FeedbackConfig::period_min_us)),
    row("feedback.period_max_us", uint32_t{1100}, uint32_t{2000}, Applies::LIVE,
        ofAxis(&AxisConfig_t::feedback, &ShaftUnwrapperConfig_t::periodMaxUs),
        axisField(&starfinder_AxisConfig::feedback, &starfinder_FeedbackConfig::has_period_max_us,
                  &starfinder_FeedbackConfig::period_max_us)),
    // Lower bound: twice the worst measured NVS save, 26.5 ms, rounded up (config-store.md).
    row("feedback.stale_timeout_us", uint64_t{60'000}, uint64_t{100'000}, Applies::LIVE,
        ofAxis(&AxisConfig_t::feedback, &ShaftUnwrapperConfig_t::staleTimeoutUs),
        axisField(&starfinder_AxisConfig::feedback,
                  &starfinder_FeedbackConfig::has_stale_timeout_us,
                  &starfinder_FeedbackConfig::stale_timeout_us)),
    row("feedback.max_shaft_speed_dps", 100.0, 1500.0, Applies::LIVE,
        ofAxis(&AxisConfig_t::feedback, &ShaftUnwrapperConfig_t::maxShaftSpeedDps),
        axisField(&starfinder_AxisConfig::feedback,
                  &starfinder_FeedbackConfig::has_max_shaft_speed_dps,
                  &starfinder_FeedbackConfig::max_shaft_speed_dps)),
    row("pid.kp", 0.0, 1.0, Applies::LIVE, ofAxis(&AxisConfig_t::pid, &PidConfig_t::kP),
        axisField(&starfinder_AxisConfig::pid, &starfinder_PidConfig::has_kp,
                  &starfinder_PidConfig::kp)),
    row("pid.ki", 0.0, 1.0, Applies::LIVE, ofAxis(&AxisConfig_t::pid, &PidConfig_t::kI),
        axisField(&starfinder_AxisConfig::pid, &starfinder_PidConfig::has_ki,
                  &starfinder_PidConfig::ki)),
    row("pid.kd", 0.0, 0.1, Applies::LIVE, ofAxis(&AxisConfig_t::pid, &PidConfig_t::kD),
        axisField(&starfinder_AxisConfig::pid, &starfinder_PidConfig::has_kd,
                  &starfinder_PidConfig::kd)),
    row("pid.integral_limit", 0.0, 1.0, Applies::LIVE,
        ofAxis(&AxisConfig_t::pid, &PidConfig_t::integralLimit),
        axisField(&starfinder_AxisConfig::pid, &starfinder_PidConfig::has_integral_limit,
                  &starfinder_PidConfig::integral_limit)),
    row("pid.derivative_filter_us", uint64_t{0}, uint64_t{1'000'000}, Applies::LIVE,
        ofAxis(&AxisConfig_t::pid, &PidConfig_t::derivativeFilterUs),
        axisField(&starfinder_AxisConfig::pid, &starfinder_PidConfig::has_derivative_filter_us,
                  &starfinder_PidConfig::derivative_filter_us)),
    row("output.center_us", uint32_t{1400}, uint32_t{1600}, Applies::LIVE,
        ofAxis(&AxisConfig_t::output, &OutputMapConfig_t::centerUs),
        axisField(&starfinder_AxisConfig::output, &starfinder_OutputConfig::has_center_us,
                  &starfinder_OutputConfig::center_us)),
    row("output.deadband_us", uint32_t{0}, uint32_t{100}, Applies::LIVE,
        ofAxis(&AxisConfig_t::output, &OutputMapConfig_t::deadbandUs),
        axisField(&starfinder_AxisConfig::output, &starfinder_OutputConfig::has_deadband_us,
                  &starfinder_OutputConfig::deadband_us)),
    row("output.max_offset_us", uint32_t{50}, uint32_t{400}, Applies::LIVE,
        ofAxis(&AxisConfig_t::output, &OutputMapConfig_t::maxOffsetUs),
        axisField(&starfinder_AxisConfig::output, &starfinder_OutputConfig::has_max_offset_us,
                  &starfinder_OutputConfig::max_offset_us)),
    row("output.min_speed_dps", 0.0, 200.0, Applies::LIVE,
        ofAxis(&AxisConfig_t::output, &OutputMapConfig_t::minSpeedDps),
        axisField(&starfinder_AxisConfig::output, &starfinder_OutputConfig::has_min_speed_dps,
                  &starfinder_OutputConfig::min_speed_dps)),
    row("output.max_speed_dps", 1.0, 1000.0, Applies::LIVE,
        ofAxis(&AxisConfig_t::output, &OutputMapConfig_t::maxSpeedDps),
        axisField(&starfinder_AxisConfig::output, &starfinder_OutputConfig::has_max_speed_dps,
                  &starfinder_OutputConfig::max_speed_dps)),
    row("gear_ratio", 0.01, 1000.0, Applies::AT_BOOT, ofAxis(&AxisConfig_t::gearRatio),
        axisField(&starfinder_AxisConfig::has_gear_ratio, &starfinder_AxisConfig::gear_ratio)),
    row("reversed", false, true, Applies::AT_BOOT, ofAxis(&AxisConfig_t::reversed),
        axisField(&starfinder_AxisConfig::has_reversed, &starfinder_AxisConfig::reversed)),
    row("hold_band_deg", 0.0, 10.0, Applies::LIVE, ofAxis(&AxisConfig_t::holdBandDeg),
        axisField(&starfinder_AxisConfig::has_hold_band_deg,
                  &starfinder_AxisConfig::hold_band_deg)),
    row("settle_tolerance_deg", 0.0, 10.0, Applies::LIVE,
        ofShaper(&ShaperConfig_t::settleToleranceDeg),
        axisField(&starfinder_AxisConfig::has_settle_tolerance_deg,
                  &starfinder_AxisConfig::settle_tolerance_deg)),
    // Safety caps: the upper bound is the loosest allowed, so config can only tighten them.
    row("max_rate_dps", 1.0, 180.0, Applies::LIVE, ofCaps(&AxisCaps_t::maxRateDps),
        axisField(&starfinder_AxisConfig::has_max_rate_dps, &starfinder_AxisConfig::max_rate_dps)),
    row("max_accel_dps2", 1.0, 360.0, Applies::LIVE, ofCaps(&AxisCaps_t::maxAccelDps2),
        axisField(&starfinder_AxisConfig::has_max_accel_dps2,
                  &starfinder_AxisConfig::max_accel_dps2))};

// The rows of the single sections, in the wire message's field order.
constexpr std::tuple GLOBAL_PARAMS{
    // Tighten only: the upper bound is the loosest allowed.
    row("supervisor.horizon_limit_deg", 0.0, 45.0, Applies::LIVE,
        ofControl(&ControlLoopConfig_t::supervisor, &SupervisorConfig_t::horizonLimitDeg),
        field(&starfinder_Config::supervisor, &starfinder_SupervisorConfig::has_horizon_limit_deg,
              &starfinder_SupervisorConfig::horizon_limit_deg)),
    row("supervisor.horizon_hysteresis_deg", 0.5, 10.0, Applies::LIVE,
        ofControl(&ControlLoopConfig_t::supervisor, &SupervisorConfig_t::horizonHysteresisDeg),
        field(&starfinder_Config::supervisor,
              &starfinder_SupervisorConfig::has_horizon_hysteresis_deg,
              &starfinder_SupervisorConfig::horizon_hysteresis_deg)),
    // Tighten only: the upper bound is the loosest allowed.
    row("supervisor.imu_implausible_timeout_us", uint64_t{100'000}, uint64_t{2'000'000},
        Applies::LIVE,
        ofControl(&ControlLoopConfig_t::supervisor, &SupervisorConfig_t::imuImplausibleTimeoutUs),
        field(&starfinder_Config::supervisor,
              &starfinder_SupervisorConfig::has_imu_implausible_timeout_us,
              &starfinder_SupervisorConfig::imu_implausible_timeout_us)),
    row("supervisor.settle_timeout_us", uint64_t{1'000'000}, uint64_t{30'000'000}, Applies::LIVE,
        ofControl(&ControlLoopConfig_t::supervisor, &SupervisorConfig_t::settleTimeoutUs),
        field(&starfinder_Config::supervisor, &starfinder_SupervisorConfig::has_settle_timeout_us,
              &starfinder_SupervisorConfig::settle_timeout_us)),
    row("imu.gravity_tolerance_g", 0.02, 0.3, Applies::LIVE,
        ofControl(&ControlLoopConfig_t::imu, &ImuConfig_t::gravityToleranceG),
        field(&starfinder_Config::imu, &starfinder_ImuConfig::has_gravity_tolerance_g,
              &starfinder_ImuConfig::gravity_tolerance_g)),
    row("imu.filter_time_constant_us", uint64_t{0}, uint64_t{2'000'000}, Applies::LIVE,
        ofControl(&ControlLoopConfig_t::imu, &ImuConfig_t::filterTimeConstantUs),
        field(&starfinder_Config::imu, &starfinder_ImuConfig::has_filter_time_constant_us,
              &starfinder_ImuConfig::filter_time_constant_us)),
    // Lower bound: twice the worst measured NVS save, 26.5 ms, rounded up (config-store.md).
    row("imu.stale_timeout_us", uint64_t{60'000}, uint64_t{1'000'000}, Applies::LIVE,
        ofControl(&ControlLoopConfig_t::imu, &ImuConfig_t::staleTimeoutUs),
        field(&starfinder_Config::imu, &starfinder_ImuConfig::has_stale_timeout_us,
              &starfinder_ImuConfig::stale_timeout_us)),
    row("network.telemetry_rate_hz", MIN_TELEMETRY_RATE_HZ, MAX_TELEMETRY_RATE_HZ, Applies::AT_BOOT,
        ofConfig(&Config_t::network, &NetworkConfig_t::telemetryRateHz),
        field(&starfinder_Config::network, &starfinder_NetworkConfig::has_telemetry_rate_hz,
              &starfinder_NetworkConfig::telemetry_rate_hz)),
    row("network.link_silence_timeout_us", uint64_t{1'000'000}, uint64_t{10'000'000},
        Applies::AT_BOOT, ofConfig(&Config_t::network, &NetworkConfig_t::linkSilenceTimeoutUs),
        field(&starfinder_Config::network, &starfinder_NetworkConfig::has_link_silence_timeout_us,
              &starfinder_NetworkConfig::link_silence_timeout_us)),
    // Lower bound: two of the receiver's 1 s periods, so one lost sentence keeps the fix.
    row("gps.stale_timeout_us", uint64_t{2'000'000}, uint64_t{60'000'000}, Applies::AT_BOOT,
        ofConfig(&Config_t::gps, &GpsConfig_t::staleTimeoutUs),
        field(&starfinder_Config::gps, &starfinder_GpsConfig::has_stale_timeout_us,
              &starfinder_GpsConfig::stale_timeout_us)),
    row("log_forwarder.min_level", starfinder_LogLevel_LOG_LEVEL_ERROR,
        starfinder_LogLevel_LOG_LEVEL_VERBOSE, Applies::AT_BOOT,
        ofConfig(&Config_t::logForwarder, &LogForwarderConfig_t::minLevel),
        field(&starfinder_Config::log_forwarder, &starfinder_LogForwarderSection::has_min_level,
              &starfinder_LogForwarderSection::min_level)),
    // The forwarder queue holds 64 lines, so sending more per pass than that is meaningless.
    row("log_forwarder.lines_per_step", uint32_t{1}, uint32_t{64}, Applies::AT_BOOT,
        ofConfig(&Config_t::logForwarder, &LogForwarderConfig_t::linesPerStep),
        field(&starfinder_Config::log_forwarder,
              &starfinder_LogForwarderSection::has_lines_per_step,
              &starfinder_LogForwarderSection::lines_per_step))};

/// Call `visit(param, axis, prefix)` for every row, per-axis rows once per axis, in the wire
/// message's field order, until it returns true.
///
/// @param[in] visit the visitor; `prefix` is the axis name, or empty for a global row.
///
/// @return true if `visit` stopped the walk.
template <typename Visit>
bool forEachParam(const Visit& visit)
{
  for (std::size_t axis{}; axis < AXIS_COUNT; ++axis)
  {
    const bool stopped{std::apply([&](const auto&... param)
                                  { return (visit(param, axis, AXIS_NAMES.at(axis)) || ...); },
                                  AXIS_PARAMS)};
    if (stopped)
    {
      return true;
    }
  }
  return std::apply([&](const auto&... param)
                    { return (visit(param, std::size_t{}, std::string_view{}) || ...); },
                    GLOBAL_PARAMS);
}

/// The length of the longest field path in the table.
///
/// @return the length, without a terminator.
consteval std::size_t longestPath()
{
  std::size_t longest{};
  const std::size_t longestAxis{std::ranges::max(AXIS_NAMES, {}, &std::string_view::size).size() +
                                1};
  std::apply([&](const auto&... param)
             { ((longest = std::max(longest, longestAxis + param.name.size())), ...); },
             AXIS_PARAMS);
  std::apply([&](const auto&... param) { ((longest = std::max(longest, param.name.size())), ...); },
             GLOBAL_PARAMS);
  return longest;
}
static_assert(longestPath() < FIELD_PATH_SIZE, "a field path does not fit Rejected.detail");

/// Join an axis prefix and a row name into a field path.
///
/// @param[in] prefix the axis name, or empty.
/// @param[in] name the row's name.
///
/// @return the terminated path.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): joined in order; names say which.
FieldPath pathOf(std::string_view prefix, std::string_view name)
{
  FieldPath path{};
  std::size_t length{};
  const auto append{[&](std::string_view text)
                    {
                      for (const char ch : text)
                      {
                        path.at(length++) = ch;
                      }
                    }};
  if (!prefix.empty())
  {
    append(prefix);
    append(".");
  }
  append(name);
  return path;
}

/// Whether a value lies within its row's bounds; NaN and ±infinity never do.
///
/// @param[in] value the value.
/// @param[in] min the smallest valid value.
/// @param[in] max the largest valid value.
///
/// @return true if valid.
template <typename T>
bool inBounds(T value, T min, T max)
{
  if constexpr (std::is_same_v<T, bool>)
  {
    return true;
  }
  else
  {
    // Written so that a NaN, which fails every comparison, is out of bounds.
    return value >= min && value <= max;
  }
}

/// The first cross-field rule one axis breaks, named by the field the rule constrains.
///
/// @param[in] axis the axis's section.
/// @param[in] shaper the axis's shaper section.
///
/// @return the row name (without the axis prefix), or none.
std::optional<std::string_view> brokenRule(const AxisConfig_t& axis, const ShaperConfig_t& shaper)
{
  const ShaftUnwrapperConfig_t& feedback{axis.feedback};
  const OutputMapConfig_t& output{axis.output};
  if (!(feedback.dutyMax > feedback.dutyMin))
  {
    return "feedback.duty_max";
  }
  if (!(feedback.periodMaxUs > feedback.periodMinUs))
  {
    return "feedback.period_max_us";
  }
  if (!(output.maxSpeedDps >= output.minSpeedDps))
  {
    return "output.max_speed_dps";
  }
  // At or below the deadband every command gives the same pulse: full on or off.
  if (!(output.maxOffsetUs > output.deadbandUs))
  {
    return "output.max_offset_us";
  }
  const auto centerUs{static_cast<int64_t>(output.centerUs)};
  const auto offsetUs{static_cast<int64_t>(output.maxOffsetUs)};
  if (centerUs - offsetUs < SERVO_MIN_PULSE_US || centerUs + offsetUs > SERVO_MAX_PULSE_US)
  {
    return "output.max_offset_us";
  }
  if (!(shaper.settleToleranceDeg >= axis.holdBandDeg))
  {
    return "settle_tolerance_deg";
  }
  return std::nullopt;
}

} // namespace

LogLevel toCoreLevel(starfinder_LogLevel level)
{
  switch (level)
  {
  case starfinder_LogLevel_LOG_LEVEL_ERROR:
    return LogLevel::ERROR;
  case starfinder_LogLevel_LOG_LEVEL_WARN:
    return LogLevel::WARN;
  case starfinder_LogLevel_LOG_LEVEL_DEBUG:
    return LogLevel::DEBUG;
  case starfinder_LogLevel_LOG_LEVEL_VERBOSE:
    return LogLevel::VERBOSE;
  case starfinder_LogLevel_LOG_LEVEL_INFO:
  case starfinder_LogLevel_LOG_LEVEL_UNSPECIFIED:
    break;
  }
  return LogLevel::INFO;
}

std::expected<Config_t, FieldPath> mergeConfig(const Config_t& base,
                                               const starfinder_Config& changes)
{
  Config_t merged{base};
  forEachParam(
      [&](const auto& param, std::size_t axis, std::string_view /*prefix*/)
      {
        const auto [present, value]{param.wire(changes, axis)};
        if (present)
        {
          param.value(merged, axis) = value;
        }
        return false;
      });
  if (auto valid{validateConfig(merged)}; !valid)
  {
    return std::unexpected{valid.error()};
  }
  return merged;
}

std::expected<void, FieldPath> validateConfig(const Config_t& config)
{
  std::optional<FieldPath> invalid;
  forEachParam(
      [&](const auto& param, std::size_t axis, std::string_view prefix)
      {
        if (inBounds(param.value(config, axis), param.min, param.max))
        {
          return false;
        }
        invalid = pathOf(prefix, param.name);
        return true;
      });
  if (invalid)
  {
    return std::unexpected{*invalid};
  }
  for (std::size_t axis{}; axis < AXIS_COUNT; ++axis)
  {
    if (const auto rule{brokenRule(config.control.axes.at(axis), config.control.shapers.at(axis))})
    {
      return std::unexpected{pathOf(AXIS_NAMES.at(axis), *rule)};
    }
  }
  return {};
}

starfinder_Config toWire(const Config_t& config)
{
  starfinder_Config wire starfinder_Config_init_zero;
  wire.has_az = wire.has_el = wire.has_focus = true;
  wire.has_supervisor = wire.has_imu = wire.has_network = wire.has_gps = true;
  wire.has_log_forwarder = true;
  for (std::size_t axis{}; axis < AXIS_COUNT; ++axis)
  {
    starfinder_AxisConfig& wireAxisConfig{wireAxis(wire, axis)};
    wireAxisConfig.has_feedback = wireAxisConfig.has_pid = wireAxisConfig.has_output = true;
  }
  forEachParam(
      [&](const auto& param, std::size_t axis, std::string_view /*prefix*/)
      {
        auto [present, value]{param.wire(wire, axis)};
        present = true;
        value = param.value(config, axis);
        return false;
      });
  return wire;
}

bool needsReboot(const Config_t& running, const Config_t& next)
{
  return forEachParam(
      [&](const auto& param, std::size_t axis, std::string_view /*prefix*/)
      {
        return param.applies == Applies::AT_BOOT &&
               param.value(running, axis) != param.value(next, axis);
      });
}

} // namespace core
