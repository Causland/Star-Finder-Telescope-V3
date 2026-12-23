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
///
/// `value(config, axis)` gives the value in a `Config_t`, and `wire(message, axis)` ties the
/// field's presence flag and value in a `starfinder_Config`; both work on const and non-const
/// arguments. Global rows ignore `axis`.
template <typename T, typename Value, typename Wire>
struct Param
{
  std::string_view name; ///< Field path; per-axis rows omit the axis prefix.
  T min{};               ///< Smallest valid value, inclusive.
  T max{};               ///< Largest valid value, inclusive.
  Applies applies{};     ///< When a change takes effect.
  Value value;           ///< Where the value lives in `Config_t`.
  Wire wire;             ///< Where the field lives in `starfinder_Config`.
};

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

// The rows of one axis, in the wire message's field order. Run once per axis.
// Supervisor caps and the shaper tolerance are per axis on the wire, as a person tunes them.
constexpr std::tuple AXIS_PARAMS{
    Param{.name = "feedback.duty_min", .min = 0.01, .max = 0.10, .applies = Applies::AT_BOOT,
          .value = [](auto& c, std::size_t a) -> auto& { return c.control.axes.at(a).feedback.dutyMin; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& f{wireAxis(w, a).feedback};
            return std::tie(f.has_duty_min, f.duty_min);
          }},
    Param{.name = "feedback.duty_max", .min = 0.90, .max = 0.99, .applies = Applies::AT_BOOT,
          .value = [](auto& c, std::size_t a) -> auto& { return c.control.axes.at(a).feedback.dutyMax; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& f{wireAxis(w, a).feedback};
            return std::tie(f.has_duty_max, f.duty_max);
          }},
    Param{.name = "feedback.period_min_us", .min = uint32_t{500}, .max = uint32_t{1100}, .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t a) -> auto& { return c.control.axes.at(a).feedback.periodMinUs; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& f{wireAxis(w, a).feedback};
            return std::tie(f.has_period_min_us, f.period_min_us);
          }},
    Param{.name = "feedback.period_max_us", .min = uint32_t{1100}, .max = uint32_t{2000}, .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t a) -> auto& { return c.control.axes.at(a).feedback.periodMaxUs; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& f{wireAxis(w, a).feedback};
            return std::tie(f.has_period_max_us, f.period_max_us);
          }},
    // Lower bound: twice the worst measured NVS save, 26.5 ms, rounded up (config-store.md).
    Param{.name = "feedback.stale_timeout_us", .min = uint64_t{60'000}, .max = uint64_t{100'000}, .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t a) -> auto&
          { return c.control.axes.at(a).feedback.staleTimeoutUs; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& f{wireAxis(w, a).feedback};
            return std::tie(f.has_stale_timeout_us, f.stale_timeout_us);
          }},
    Param{.name = "feedback.max_shaft_speed_dps", .min = 100.0, .max = 1500.0, .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t a) -> auto&
          { return c.control.axes.at(a).feedback.maxShaftSpeedDps; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& f{wireAxis(w, a).feedback};
            return std::tie(f.has_max_shaft_speed_dps, f.max_shaft_speed_dps);
          }},
    Param{.name = "pid.kp", .min = 0.0, .max = 1.0, .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t a) -> auto& { return c.control.axes.at(a).pid.kP; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& p{wireAxis(w, a).pid};
            return std::tie(p.has_kp, p.kp);
          }},
    Param{.name = "pid.ki", .min = 0.0, .max = 1.0, .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t a) -> auto& { return c.control.axes.at(a).pid.kI; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& p{wireAxis(w, a).pid};
            return std::tie(p.has_ki, p.ki);
          }},
    Param{.name = "pid.kd", .min = 0.0, .max = 0.1, .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t a) -> auto& { return c.control.axes.at(a).pid.kD; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& p{wireAxis(w, a).pid};
            return std::tie(p.has_kd, p.kd);
          }},
    Param{.name = "pid.integral_limit", .min = 0.0, .max = 1.0, .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t a) -> auto& { return c.control.axes.at(a).pid.integralLimit; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& p{wireAxis(w, a).pid};
            return std::tie(p.has_integral_limit, p.integral_limit);
          }},
    Param{.name = "pid.derivative_filter_us", .min = uint64_t{0}, .max = uint64_t{1'000'000}, .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t a) -> auto&
          { return c.control.axes.at(a).pid.derivativeFilterUs; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& p{wireAxis(w, a).pid};
            return std::tie(p.has_derivative_filter_us, p.derivative_filter_us);
          }},
    Param{.name = "output.center_us", .min = uint32_t{1400}, .max = uint32_t{1600}, .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t a) -> auto& { return c.control.axes.at(a).output.centerUs; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& o{wireAxis(w, a).output};
            return std::tie(o.has_center_us, o.center_us);
          }},
    Param{.name = "output.deadband_us", .min = uint32_t{0}, .max = uint32_t{100}, .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t a) -> auto& { return c.control.axes.at(a).output.deadbandUs; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& o{wireAxis(w, a).output};
            return std::tie(o.has_deadband_us, o.deadband_us);
          }},
    Param{.name = "output.max_offset_us", .min = uint32_t{50}, .max = uint32_t{400}, .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t a) -> auto& { return c.control.axes.at(a).output.maxOffsetUs; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& o{wireAxis(w, a).output};
            return std::tie(o.has_max_offset_us, o.max_offset_us);
          }},
    Param{.name = "output.min_speed_dps", .min = 0.0, .max = 200.0, .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t a) -> auto& { return c.control.axes.at(a).output.minSpeedDps; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& o{wireAxis(w, a).output};
            return std::tie(o.has_min_speed_dps, o.min_speed_dps);
          }},
    Param{.name = "output.max_speed_dps", .min = 1.0, .max = 1000.0, .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t a) -> auto& { return c.control.axes.at(a).output.maxSpeedDps; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& o{wireAxis(w, a).output};
            return std::tie(o.has_max_speed_dps, o.max_speed_dps);
          }},
    Param{.name = "gear_ratio", .min = 0.01, .max = 1000.0, .applies = Applies::AT_BOOT,
          .value = [](auto& c, std::size_t a) -> auto& { return c.control.axes.at(a).gearRatio; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& x{wireAxis(w, a)};
            return std::tie(x.has_gear_ratio, x.gear_ratio);
          }},
    Param{.name = "reversed", .min = false, .max = true, .applies = Applies::AT_BOOT,
          .value = [](auto& c, std::size_t a) -> auto& { return c.control.axes.at(a).reversed; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& x{wireAxis(w, a)};
            return std::tie(x.has_reversed, x.reversed);
          }},
    Param{.name = "hold_band_deg", .min = 0.0, .max = 10.0, .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t a) -> auto& { return c.control.axes.at(a).holdBandDeg; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& x{wireAxis(w, a)};
            return std::tie(x.has_hold_band_deg, x.hold_band_deg);
          }},
    Param{.name = "settle_tolerance_deg", .min = 0.0, .max = 10.0, .applies = Applies::LIVE, .value = [](auto& c, std::size_t a) -> auto&
          { return c.control.shapers.at(a).settleToleranceDeg; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& x{wireAxis(w, a)};
            return std::tie(x.has_settle_tolerance_deg, x.settle_tolerance_deg);
          }},
    // Safety caps: the upper bound is the loosest allowed, so config can only tighten them.
    Param{.name = "max_rate_dps", .min = 1.0, .max = 180.0, .applies = Applies::LIVE, .value = [](auto& c, std::size_t a) -> auto&
          { return c.control.supervisor.caps.at(a).maxRateDps; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& x{wireAxis(w, a)};
            return std::tie(x.has_max_rate_dps, x.max_rate_dps);
          }},
    Param{.name = "max_accel_dps2", .min = 1.0, .max = 360.0, .applies = Applies::LIVE, .value = [](auto& c, std::size_t a) -> auto&
          { return c.control.supervisor.caps.at(a).maxAccelDps2; },
          .wire = [](auto& w, std::size_t a)
          {
            auto& x{wireAxis(w, a)};
            return std::tie(x.has_max_accel_dps2, x.max_accel_dps2);
          }},
};

// The rows of the single sections, in the wire message's field order.
// The accessors are generic: merge and toWire call them on non-const arguments.
// cppcheck-suppress-begin constParameterReference
constexpr std::tuple GLOBAL_PARAMS{
    // Tighten only: the upper bound is the loosest allowed.
    Param{.name = "supervisor.horizon_limit_deg",
          .min = 0.0,
          .max = 45.0,
          .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t /*axis*/) -> auto&
          { return c.control.supervisor.horizonLimitDeg; },
          .wire = [](auto& w, std::size_t /*axis*/)
          { return std::tie(w.supervisor.has_horizon_limit_deg, w.supervisor.horizon_limit_deg); }},
    Param{.name = "supervisor.horizon_hysteresis_deg",
          .min = 0.5,
          .max = 10.0,
          .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t /*axis*/) -> auto&
          { return c.control.supervisor.horizonHysteresisDeg; },
          .wire =
              [](auto& w, std::size_t /*axis*/)
          {
            return std::tie(w.supervisor.has_horizon_hysteresis_deg,
                            w.supervisor.horizon_hysteresis_deg);
          }},
    // Tighten only: the upper bound is the loosest allowed.
    Param{.name = "supervisor.imu_implausible_timeout_us",
          .min = uint64_t{100'000},
          .max = uint64_t{2'000'000},
          .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t /*axis*/) -> auto&
          { return c.control.supervisor.imuImplausibleTimeoutUs; },
          .wire =
              [](auto& w, std::size_t /*axis*/)
          {
            return std::tie(w.supervisor.has_imu_implausible_timeout_us,
                            w.supervisor.imu_implausible_timeout_us);
          }},
    Param{.name = "supervisor.settle_timeout_us",
          .min = uint64_t{1'000'000},
          .max = uint64_t{30'000'000},
          .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t /*axis*/) -> auto&
          { return c.control.supervisor.settleTimeoutUs; },
          .wire = [](auto& w, std::size_t /*axis*/)
          { return std::tie(w.supervisor.has_settle_timeout_us, w.supervisor.settle_timeout_us); }},
    Param{.name = "imu.gravity_tolerance_g",
          .min = 0.02,
          .max = 0.3,
          .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t /*axis*/) -> auto&
          { return c.control.imu.gravityToleranceG; },
          .wire = [](auto& w, std::size_t /*axis*/)
          { return std::tie(w.imu.has_gravity_tolerance_g, w.imu.gravity_tolerance_g); }},
    Param{.name = "imu.filter_time_constant_us",
          .min = uint64_t{0},
          .max = uint64_t{2'000'000},
          .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t /*axis*/) -> auto&
          { return c.control.imu.filterTimeConstantUs; },
          .wire = [](auto& w, std::size_t /*axis*/)
          { return std::tie(w.imu.has_filter_time_constant_us, w.imu.filter_time_constant_us); }},
    // Lower bound: twice the worst measured NVS save, 26.5 ms, rounded up (config-store.md).
    Param{.name = "imu.stale_timeout_us",
          .min = uint64_t{60'000},
          .max = uint64_t{1'000'000},
          .applies = Applies::LIVE,
          .value = [](auto& c, std::size_t /*axis*/) -> auto&
          { return c.control.imu.staleTimeoutUs; },
          .wire = [](auto& w, std::size_t /*axis*/)
          { return std::tie(w.imu.has_stale_timeout_us, w.imu.stale_timeout_us); }},
    Param{.name = "network.telemetry_rate_hz",
          .min = MIN_TELEMETRY_RATE_HZ,
          .max = MAX_TELEMETRY_RATE_HZ,
          .applies = Applies::AT_BOOT,
          .value = [](auto& c, std::size_t /*axis*/) -> auto& { return c.network.telemetryRateHz; },
          .wire = [](auto& w, std::size_t /*axis*/)
          { return std::tie(w.network.has_telemetry_rate_hz, w.network.telemetry_rate_hz); }},
    Param{.name = "network.link_silence_timeout_us",
          .min = uint64_t{1'000'000},
          .max = uint64_t{10'000'000},
          .applies = Applies::AT_BOOT,
          .value = [](auto& c, std::size_t /*axis*/) -> auto&
          { return c.network.linkSilenceTimeoutUs; },
          .wire =
              [](auto& w, std::size_t /*axis*/)
          {
            return std::tie(w.network.has_link_silence_timeout_us,
                            w.network.link_silence_timeout_us);
          }},
    // Lower bound: two of the receiver's 1 s periods, so one lost sentence keeps the fix.
    Param{.name = "gps.stale_timeout_us",
          .min = uint64_t{2'000'000},
          .max = uint64_t{60'000'000},
          .applies = Applies::AT_BOOT,
          .value = [](auto& c, std::size_t /*axis*/) -> auto& { return c.gps.staleTimeoutUs; },
          .wire = [](auto& w, std::size_t /*axis*/)
          { return std::tie(w.gps.has_stale_timeout_us, w.gps.stale_timeout_us); }},
    Param{.name = "log_forwarder.min_level",
          .min = starfinder_LogLevel_LOG_LEVEL_ERROR,
          .max = starfinder_LogLevel_LOG_LEVEL_VERBOSE,
          .applies = Applies::AT_BOOT,
          .value = [](auto& c, std::size_t /*axis*/) -> auto& { return c.logForwarder.minLevel; },
          .wire = [](auto& w, std::size_t /*axis*/)
          { return std::tie(w.log_forwarder.has_min_level, w.log_forwarder.min_level); }},
    // The forwarder queue holds 64 lines, so sending more per pass than that is meaningless.
    Param{.name = "log_forwarder.lines_per_step",
          .min = uint32_t{1},
          .max = uint32_t{64},
          .applies = Applies::AT_BOOT,
          .value = [](auto& c, std::size_t /*axis*/) -> auto&
          { return c.logForwarder.linesPerStep; },
          .wire = [](auto& w, std::size_t /*axis*/)
          { return std::tie(w.log_forwarder.has_lines_per_step, w.log_forwarder.lines_per_step); }},
};
// cppcheck-suppress-end constParameterReference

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
