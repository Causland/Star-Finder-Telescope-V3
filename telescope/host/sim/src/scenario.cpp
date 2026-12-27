/// @file
/// The simulator's scenario.

#include "sim/scenario.hpp"

#include "core/axis_id.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <format>
#include <optional>
#include <string>
#include <string_view>

namespace sim
{
namespace
{

/// Result of setting one field: nothing, or why the value is not understood.
using SetResult = std::expected<void, std::string>;

/// µs per second.
constexpr double US_PER_SEC{1e6};

/// @param[in] what the kind of value wanted, such as `a number`.
/// @param[in] value the value given.
/// @return the error for a value that is not of the wanted kind.
std::unexpected<std::string> bad(std::string_view what, std::string_view value)
{
  return std::unexpected{std::format("not {}: {}", what, value)};
}

/// @param[out] field the field to set.
/// @param[in] value a finite decimal number.
/// @return nothing, or why not.
SetResult setDouble(double& field, std::string_view value)
{
  const std::optional<double> number{parseDouble(value)};
  if (!number)
  {
    return bad("a number", value);
  }
  field = *number;
  return {};
}

/// @param[out] field the field to set.
/// @param[in] value a number not below 0.
/// @return nothing, or why not.
SetResult setNonNegative(double& field, std::string_view value)
{
  const std::optional<double> number{parseDouble(value)};
  if (!number || *number < 0.0)
  {
    return bad("a number >= 0", value);
  }
  field = *number;
  return {};
}

/// @param[out] field the field to set.
/// @param[in] value a number above 0.
/// @return nothing, or why not.
SetResult setPositive(double& field, std::string_view value)
{
  const std::optional<double> number{parseDouble(value)};
  if (!number || *number <= 0.0)
  {
    return bad("a number > 0", value);
  }
  field = *number;
  return {};
}

/// @tparam T an unsigned integer type.
/// @param[out] field the field to set.
/// @param[in] value a whole decimal number that fits `T`.
/// @return nothing, or why not.
template <typename T>
SetResult setUnsigned(T& field, std::string_view value)
{
  T number{};
  const char* last{std::to_address(value.end())};
  const auto [end, error]{std::from_chars(std::to_address(value.begin()), last, number)};
  if (value.empty() || error != std::errc{} || end != last)
  {
    return bad("a whole number", value);
  }
  field = number;
  return {};
}

/// @tparam T an unsigned integer type.
/// @param[out] field the field to set.
/// @param[in] value a whole decimal number above 0 that fits `T`.
/// @return nothing, or why not.
template <typename T>
SetResult setPositiveUnsigned(T& field, std::string_view value)
{
  T number{};
  if (!setUnsigned(number, value) || number == 0)
  {
    return bad("a whole number > 0", value);
  }
  field = number;
  return {};
}

/// @param[out] field the field to set.
/// @param[in] value `true` or `false`.
/// @return nothing, or why not.
SetResult setBool(bool& field, std::string_view value)
{
  const std::optional<bool> flag{parseBool(value)};
  if (!flag)
  {
    return bad("true or false", value);
  }
  field = *flag;
  return {};
}

/// @param[out] field the field to set.
/// @param[in] value `none`, `low` or `high`.
/// @return nothing, or why not.
SetResult setGearLoad(GearLoad& field, std::string_view value)
{
  if (value == "none")
  {
    field = GearLoad::NONE;
  }
  else if (value == "low")
  {
    field = GearLoad::LOW;
  }
  else if (value == "high")
  {
    field = GearLoad::HIGH;
  }
  else
  {
    return bad("none, low or high", value);
  }
  return {};
}

/// @param[out] field the field to set.
/// @param[in] value a number, or `none` for none.
/// @return nothing, or why not.
SetResult setOptionalDouble(std::optional<double>& field, std::string_view value)
{
  if (value == "none")
  {
    field = std::nullopt;
    return {};
  }
  const std::optional<double> number{parseDouble(value)};
  if (!number)
  {
    return bad("a number or none", value);
  }
  field = number;
  return {};
}

/// @param[out] field the field to set.
/// @param[in] value three numbers separated by blanks: x y z.
/// @return nothing, or why not.
SetResult setVec3(core::Vec3_t& field, std::string_view value)
{
  std::array<double, 3> parts{};
  std::string_view rest{value};
  for (double& part : parts)
  {
    const std::size_t start{rest.find_first_not_of(" \t")};
    if (start == std::string_view::npos)
    {
      return bad("three numbers x y z", value);
    }
    rest.remove_prefix(start);
    const std::size_t end{std::min(rest.find_first_of(" \t"), rest.size())};
    const std::optional<double> number{parseDouble(rest.substr(0, end))};
    if (!number)
    {
      return bad("three numbers x y z", value);
    }
    part = *number;
    rest.remove_prefix(end);
  }
  if (rest.find_first_not_of(" \t") != std::string_view::npos)
  {
    return bad("three numbers x y z", value);
  }
  field = {.x = parts.at(0), .y = parts.at(1), .z = parts.at(2)};
  return {};
}

/// @param[out] fieldUs the field to set, in µs.
/// @param[in] value seconds, not below 0.
/// @return nothing, or why not.
SetResult setSecondsAsUs(uint64_t& fieldUs, std::string_view value)
{
  double seconds{};
  if (!setNonNegative(seconds, value))
  {
    return bad("a number of seconds >= 0", value);
  }
  fieldUs = static_cast<uint64_t>(std::llround(seconds * US_PER_SEC));
  return {};
}

/// One settable field of a `Target`: its key and how to set it.
///
/// @tparam Target the struct holding the field.
template <typename Target>
struct Field
{
  std::string_view key;                        ///< The key, without its section.
  SetResult (*set)(Target&, std::string_view); ///< Set the field from a value.
};

/// The keys of an axis section (`[az]`, `[el]`, `[focus]`).
constexpr std::array<Field<AxisParams_t>, 19> AXIS_FIELDS{{
    {.key = "start_deg",
     .set = [](AxisParams_t& a, std::string_view v) { return setDouble(a.startDeg, v); }},
    {.key = "start_shaft_deg",
     .set = [](AxisParams_t& a, std::string_view v) { return setDouble(a.startShaftDeg, v); }},
    {.key = "gear_ratio",
     .set = [](AxisParams_t& a, std::string_view v) { return setPositive(a.gearRatio, v); }},
    {.key = "reversed",
     .set = [](AxisParams_t& a, std::string_view v) { return setBool(a.reversed, v); }},
    {.key = "low_stop_deg",
     .set = [](AxisParams_t& a, std::string_view v)
     { return setOptionalDouble(a.low.stopDeg, v); }},
    {.key = "low_switch_deg",
     .set = [](AxisParams_t& a, std::string_view v)
     { return setOptionalDouble(a.low.switchDeg, v); }},
    {.key = "high_stop_deg",
     .set = [](AxisParams_t& a, std::string_view v)
     { return setOptionalDouble(a.high.stopDeg, v); }},
    {.key = "high_switch_deg",
     .set = [](AxisParams_t& a, std::string_view v)
     { return setOptionalDouble(a.high.switchDeg, v); }},
    {.key = "servo_center_us",
     .set = [](AxisParams_t& a, std::string_view v)
     { return setPositiveUnsigned(a.servo.centerUs, v); }},
    {.key = "servo_deadband_us",
     .set = [](AxisParams_t& a, std::string_view v) { return setUnsigned(a.servo.deadbandUs, v); }},
    {.key = "servo_full_speed_offset_us",
     .set = [](AxisParams_t& a, std::string_view v)
     { return setPositiveUnsigned(a.servo.fullSpeedOffsetUs, v); }},
    {.key = "servo_max_speed_dps",
     .set = [](AxisParams_t& a, std::string_view v)
     { return setNonNegative(a.servo.maxSpeedDps, v); }},
    {.key = "servo_lag_us",
     .set = [](AxisParams_t& a, std::string_view v)
     { return setUnsigned(a.servo.lagTimeConstantUs, v); }},
    {.key = "servo_noise_dps",
     .set = [](AxisParams_t& a, std::string_view v)
     { return setNonNegative(a.servo.speedNoiseDps, v); }},
    {.key = "feedback_jitter_us",
     .set = [](AxisParams_t& a, std::string_view v)
     { return setUnsigned(a.servo.feedbackJitterUs, v); }},
    {.key = "backlash_deg",
     .set = [](AxisParams_t& a, std::string_view v) { return setNonNegative(a.backlashDeg, v); }},
    {.key = "gear_load",
     .set = [](AxisParams_t& a, std::string_view v) { return setGearLoad(a.gearLoad, v); }},
    {.key = "sag_dps",
     .set = [](AxisParams_t& a, std::string_view v) { return setNonNegative(a.sagDps, v); }},
    {.key = "center_holds",
     .set = [](AxisParams_t& a, std::string_view v) { return setBool(a.centerHolds, v); }},
}};

/// The keys of `[mount]`.
constexpr std::array<Field<MountParams_t>, 1> MOUNT_FIELDS{{
    {.key = "seed",
     .set = [](MountParams_t& m, std::string_view v) { return setUnsigned(m.seed, v); }},
}};

/// The keys of `[imu]`.
constexpr std::array<Field<ImuParams_t>, 12> IMU_FIELDS{{
    {.key = "base_heading_deg",
     .set = [](ImuParams_t& i, std::string_view v) { return setDouble(i.baseHeadingDeg, v); }},
    {.key = "base_pitch_deg",
     .set = [](ImuParams_t& i, std::string_view v) { return setDouble(i.basePitchDeg, v); }},
    {.key = "base_roll_deg",
     .set = [](ImuParams_t& i, std::string_view v) { return setDouble(i.baseRollDeg, v); }},
    {.key = "field_ut",
     .set = [](ImuParams_t& i, std::string_view v) { return setPositive(i.field.totalUT, v); }},
    {.key = "inclination_deg",
     .set = [](ImuParams_t& i, std::string_view v)
     { return setDouble(i.field.inclinationDeg, v); }},
    {.key = "declination_deg",
     .set = [](ImuParams_t& i, std::string_view v)
     { return setDouble(i.field.declinationDeg, v); }},
    {.key = "accel_bias_g",
     .set = [](ImuParams_t& i, std::string_view v) { return setVec3(i.accelBiasG, v); }},
    {.key = "accel_noise_g",
     .set = [](ImuParams_t& i, std::string_view v) { return setNonNegative(i.accelNoiseG, v); }},
    {.key = "mag_bias_ut",
     .set = [](ImuParams_t& i, std::string_view v) { return setVec3(i.magBiasUT, v); }},
    {.key = "mag_noise_ut",
     .set = [](ImuParams_t& i, std::string_view v) { return setNonNegative(i.magNoiseUT, v); }},
    {.key = "sample_period_us",
     .set = [](ImuParams_t& i, std::string_view v)
     { return setPositiveUnsigned(i.samplePeriodUs, v); }},
    {.key = "seed",
     .set = [](ImuParams_t& i, std::string_view v) { return setUnsigned(i.seed, v); }},
}};

/// The keys of `[gps]`.
constexpr std::array<Field<GpsParams_t>, 5> GPS_FIELDS{{
    {.key = "lat_deg",
     .set = [](GpsParams_t& g, std::string_view v) { return setDouble(g.latDeg, v); }},
    {.key = "lon_deg",
     .set = [](GpsParams_t& g, std::string_view v) { return setDouble(g.lonDeg, v); }},
    {.key = "alt_m",
     .set = [](GpsParams_t& g, std::string_view v) { return setDouble(g.altM, v); }},
    {.key = "time_to_fix_s",
     .set = [](GpsParams_t& g, std::string_view v) { return setSecondsAsUs(g.timeToFixUs, v); }},
    {.key = "never_fix",
     .set = [](GpsParams_t& g, std::string_view v) { return setBool(g.neverFix, v); }},
}};

/// The keys of `[camera]`.
constexpr std::array<Field<CameraParams_t>, 7> CAMERA_FIELDS{{
    {.key = "best_focus_deg",
     .set = [](CameraParams_t& c, std::string_view v) { return setDouble(c.bestFocusDeg, v); }},
    {.key = "blur_px_per_deg",
     .set = [](CameraParams_t& c, std::string_view v)
     { return setNonNegative(c.blurPxPerDeg, v); }},
    {.key = "noise_levels",
     .set = [](CameraParams_t& c, std::string_view v) { return setNonNegative(c.noiseLevels, v); }},
    {.key = "seed",
     .set = [](CameraParams_t& c, std::string_view v) { return setUnsigned(c.seed, v); }},
    {.key = "picture_width_deg",
     .set = [](CameraParams_t& c, std::string_view v)
     { return setPositive(c.pictureWidthDeg, v); }},
    {.key = "picture_rotation_deg",
     .set = [](CameraParams_t& c, std::string_view v)
     { return setDouble(c.pictureRotationDeg, v); }},
    {.key = "mirrored",
     .set = [](CameraParams_t& c, std::string_view v) { return setBool(c.mirrored, v); }},
}};

/// Set one field of a section from a table.
///
/// @tparam Target the section's struct.
/// @tparam N the number of keys.
/// @param[in] fields the section's keys.
/// @param[in,out] target the section's struct.
/// @param[in] key the key, without its section.
/// @param[in] value the value.
///
/// @return nothing, none when the key is not in the table, or why the value is not understood.
template <typename Target, std::size_t N>
std::optional<SetResult> setField(const std::array<Field<Target>, N>& fields, Target& target,
                                  // NOLINTNEXTLINE(bugprone-easily-swappable-parameters): named.
                                  std::string_view key, std::string_view value)
{
  const auto* field{std::ranges::find(fields, key, &Field<Target>::key)};
  if (field == fields.end())
  {
    return std::nullopt;
  }
  return field->set(target, value);
}

/// @param[in] value `<seconds> <command>`.
/// @return the event, or why not.
std::expected<ScenarioEvent_t, std::string> parseEvent(std::string_view value)
{
  const std::size_t blank{value.find_first_of(" \t")};
  if (blank == std::string_view::npos)
  {
    return std::unexpected{"expected at = <seconds> <command>"};
  }
  uint64_t atUs{};
  if (!setSecondsAsUs(atUs, value.substr(0, blank)))
  {
    return std::unexpected{std::format("not a number of seconds >= 0: {}", value.substr(0, blank))};
  }
  std::expected<SimCommand, std::string> command{parseSimCommand(value.substr(blank))};
  if (!command)
  {
    return std::unexpected{std::move(command.error())};
  }
  return ScenarioEvent_t{.atUs = atUs, .command = *command};
}

/// @param[in] section a section name.
/// @return the axis index of an axis section (`az`, `el`, `focus`), or none for another section.
std::optional<std::size_t> axisSection(std::string_view section)
{
  constexpr std::array<std::string_view, core::AXIS_COUNT> NAMES{"az", "el", "focus"};
  const auto* name{std::ranges::find(NAMES, section)};
  if (name == NAMES.end())
  {
    return std::nullopt;
  }
  return static_cast<std::size_t>(name - NAMES.begin());
}

/// Apply one entry.
///
/// @param[in,out] scenario the scenario.
/// @param[in] entry the entry.
///
/// @return nothing, or why the entry is not understood.
SetResult applyEntry(Scenario_t& scenario, const KeyValue_t& entry)
{
  const std::size_t dot{entry.key.find('.')};
  const std::string_view section{
      std::string_view{entry.key}.substr(0, dot == std::string::npos ? 0 : dot)};
  const std::string_view key{
      std::string_view{entry.key}.substr(dot == std::string::npos ? 0 : dot + 1)};
  std::optional<SetResult> result;
  if (section == "mount")
  {
    result = setField(MOUNT_FIELDS, scenario.mount, key, entry.value);
  }
  else if (const std::optional<std::size_t> axis{axisSection(section)})
  {
    result = setField(AXIS_FIELDS, scenario.mount.axes.at(*axis), key, entry.value);
  }
  else if (section == "imu")
  {
    result = setField(IMU_FIELDS, scenario.imu, key, entry.value);
  }
  else if (section == "gps")
  {
    result = setField(GPS_FIELDS, scenario.gps, key, entry.value);
  }
  else if (section == "camera")
  {
    result = setField(CAMERA_FIELDS, scenario.camera, key, entry.value);
  }
  else if (section == "events" && key == "at")
  {
    std::expected<ScenarioEvent_t, std::string> event{parseEvent(entry.value)};
    if (!event)
    {
      return std::unexpected{std::move(event.error())};
    }
    scenario.events.push_back(*event);
    return {};
  }
  if (!result)
  {
    return std::unexpected{std::format("unknown key: {}", entry.key)};
  }
  if (!*result)
  {
    return std::unexpected{std::format("{}: {}", entry.key, result->error())};
  }
  return {};
}

} // namespace

Scenario_t defaultScenario()
{
  Scenario_t scenario{};

  // The mount's gears and elevation ends (docs/architecture/07-hardware.md, Mount).
  scenario.mount.axes.at(core::AZ).gearRatio = 6.0;
  AxisParams_t& el{scenario.mount.axes.at(core::EL)};
  el.gearRatio = 6.0;
  el.startDeg = 45.0;
  el.low = {.stopDeg = -10.0, .switchDeg = -7.0};
  el.high = {.stopDeg = 85.0, .switchDeg = 82.0};
  AxisParams_t& focus{scenario.mount.axes.at(core::FOCUS)};
  focus.low = {.stopDeg = -200.0, .switchDeg = -190.0};
  focus.high = {.stopDeg = 200.0, .switchDeg = 190.0};

  scenario.imu = {.baseHeadingDeg = 20.0,
                  .basePitchDeg = 0.0,
                  .baseRollDeg = 0.0,
                  .field = {.totalUT = 52.0, .inclinationDeg = 66.0, .declinationDeg = 6.0},
                  .accelBiasG = {},
                  .accelNoiseG = 0.002,
                  .magBiasUT = {.x = 2.0, .y = -1.5, .z = 1.0},
                  .magNoiseUT = 0.3,
                  .samplePeriodUs = 20'000,
                  .seed = 1};

  scenario.gps = {.latDeg = 40.0,
                  .lonDeg = -100.0,
                  .altM = 800.0,
                  .timeToFixUs = 5'000'000,
                  .neverFix = false,
                  .baud = 9600,
                  .rxBufferBytes = 1024};

  // 18x: the F36050's 360 mm with a 20 mm eyepiece and a star diagonal, and a camera lens that
  // sees 52° across the diagonal.
  scenario.camera = {.bestFocusDeg = 40.0,
                     .blurPxPerDeg = 0.25,
                     .noiseLevels = 0.0,
                     .seed = 1,
                     .pictureWidthDeg = 2.4,
                     .pictureRotationDeg = 0.0,
                     .mirrored = true};
  return scenario;
}

std::expected<Scenario_t, KeyValueError_t> applyKeyValues(Scenario_t scenario,
                                                          const std::vector<KeyValue_t>& entries)
{
  for (const KeyValue_t& entry : entries)
  {
    if (SetResult applied{applyEntry(scenario, entry)}; !applied)
    {
      return std::unexpected{
          KeyValueError_t{.line = entry.line, .what = std::move(applied.error())}};
    }
  }
  std::ranges::stable_sort(scenario.events, {}, &ScenarioEvent_t::atUs);
  return scenario;
}

} // namespace sim
