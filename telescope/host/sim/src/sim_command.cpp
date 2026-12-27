/// @file
/// The simulator's runtime commands.

#include "sim/sim_command.hpp"

#include "sim/key_value_file.hpp"

#include <array>
#include <cstddef>
#include <format>
#include <iterator>
#include <type_traits>
#include <vector>

namespace sim
{
namespace
{

/// Word of each axis, indexed by `core::AxisId`.
constexpr std::array<std::string_view, core::AXIS_COUNT> AXIS_WORDS{"az", "el", "focus"};

/// @param[in] text a line.
/// @return its words, split at spaces and tabs.
std::vector<std::string_view> splitWords(std::string_view text)
{
  std::vector<std::string_view> result;
  constexpr std::string_view BLANKS{" \t\r\n"};
  std::size_t start{text.find_first_not_of(BLANKS)};
  while (start != std::string_view::npos)
  {
    const std::size_t end{text.find_first_of(BLANKS, start)};
    result.push_back(text.substr(start, end == std::string_view::npos ? end : end - start));
    start = end == std::string_view::npos ? end : text.find_first_not_of(BLANKS, end);
  }
  return result;
}

/// @param[in] word `az`, `el`, or `focus`.
/// @return the axis, or none for any other word.
std::optional<core::AxisId> parseAxis(std::string_view word)
{
  for (std::size_t axis{}; axis < core::AXIS_COUNT; ++axis)
  {
    if (word == AXIS_WORDS.at(axis))
    {
      return static_cast<core::AxisId>(axis);
    }
  }
  return std::nullopt;
}

/// @param[in] word `on` or `off`.
/// @return true for `on`, false for `off`, none for any other word.
std::optional<bool> parseOnOff(std::string_view word)
{
  if (word == "on")
  {
    return true;
  }
  if (word == "off")
  {
    return false;
  }
  return std::nullopt;
}

/// @param[in] words the command's words, `feedback_lost` first.
/// @return the command, or why not.
std::expected<SimCommand, std::string> parseFeedbackLost(const std::vector<std::string_view>& words)
{
  if (words.size() != 3)
  {
    return std::unexpected{"usage: feedback_lost <az|el|focus> <on|off>"};
  }
  const std::optional<core::AxisId> axis{parseAxis(words.at(1))};
  if (!axis)
  {
    return std::unexpected{std::format("feedback_lost: not an axis: {}", words.at(1))};
  }
  const std::optional<bool> lost{parseOnOff(words.at(2))};
  if (!lost)
  {
    return std::unexpected{std::format("feedback_lost: not on or off: {}", words.at(2))};
  }
  return FeedbackLostCommand_t{.axis = *axis, .lost = *lost};
}

/// @param[in] words the command's words, `switch_stuck` first.
/// @return the command, or why not.
std::expected<SimCommand, std::string> parseSwitchStuck(const std::vector<std::string_view>& words)
{
  if (words.size() != 4)
  {
    return std::unexpected{"usage: switch_stuck <el|focus> <low|high> <pressed|released|off>"};
  }
  const std::optional<core::AxisId> axis{parseAxis(words.at(1))};
  if (!axis || *axis == core::AxisId::AZ)
  {
    return std::unexpected{std::format("switch_stuck: not el or focus: {}", words.at(1))};
  }
  if (words.at(2) != "low" && words.at(2) != "high")
  {
    return std::unexpected{std::format("switch_stuck: not low or high: {}", words.at(2))};
  }
  std::optional<bool> pressed;
  if (words.at(3) == "pressed")
  {
    pressed = true;
  }
  else if (words.at(3) == "released")
  {
    pressed = false;
  }
  else if (words.at(3) != "off")
  {
    return std::unexpected{
        std::format("switch_stuck: not pressed, released, or off: {}", words.at(3))};
  }
  return SwitchStuckCommand_t{.axis = *axis,
                              .end = words.at(2) == "low" ? LimitEnd::LOW : LimitEnd::HIGH,
                              .pressed = pressed};
}

/// @param[in] words the command's words, `gps_fix` first.
/// @return the command, or why not.
std::expected<SimCommand, std::string> parseGpsFix(const std::vector<std::string_view>& words)
{
  if (words.size() != 2)
  {
    return std::unexpected{"usage: gps_fix <on|off>"};
  }
  const std::optional<bool> enabled{parseOnOff(words.at(1))};
  if (!enabled)
  {
    return std::unexpected{std::format("gps_fix: not on or off: {}", words.at(1))};
  }
  return GpsFixCommand_t{.enabled = *enabled};
}

/// @param[in] words the command's words, `sky` first.
/// @return the command, or why not.
std::expected<SimCommand, std::string> parseSky(const std::vector<std::string_view>& words)
{
  constexpr std::size_t NUMBERS{4};
  if (words.size() % NUMBERS != 1)
  {
    return std::unexpected{"usage: sky [<az> <el> <diameter> <level>]..."};
  }
  SkyCommand_t sky;
  for (std::size_t first{1}; first < words.size(); first += NUMBERS)
  {
    std::array<double, NUMBERS> numbers{};
    for (std::size_t i{}; i < NUMBERS; ++i)
    {
      const std::optional<double> number{parseDouble(words.at(first + i))};
      // The diameter and the level are not below 0.
      if (!number || (i >= 2 && *number < 0.0))
      {
        return std::unexpected{std::format("sky: not a usable number: {}", words.at(first + i))};
      }
      numbers.at(i) = *number;
    }
    sky.targets.push_back(
        {.azDeg = numbers[0], .elDeg = numbers[1], .diameterDeg = numbers[2], .level = numbers[3]});
  }
  return sky;
}

} // namespace

std::expected<SimCommand, std::string> parseSimCommand(std::string_view text)
{
  const std::vector<std::string_view> parts{splitWords(text)};
  if (parts.empty())
  {
    return std::unexpected{"empty command"};
  }
  if (parts.front() == "feedback_lost")
  {
    return parseFeedbackLost(parts);
  }
  if (parts.front() == "switch_stuck")
  {
    return parseSwitchStuck(parts);
  }
  if (parts.front() == "gps_fix")
  {
    return parseGpsFix(parts);
  }
  if (parts.front() == "sky")
  {
    return parseSky(parts);
  }
  return std::unexpected{std::format("unknown command: {}", parts.front())};
}

std::string simCommandText(const SimCommand& command)
{
  return std::visit(
      [](const auto& value) -> std::string
      {
        using Command = std::decay_t<decltype(value)>;
        if constexpr (std::is_same_v<Command, FeedbackLostCommand_t>)
        {
          return std::format("feedback_lost {} {}", AXIS_WORDS.at(core::index(value.axis)),
                             value.lost ? "on" : "off");
        }
        else if constexpr (std::is_same_v<Command, SwitchStuckCommand_t>)
        {
          std::string_view state{"off"};
          if (value.pressed)
          {
            state = *value.pressed ? "pressed" : "released";
          }
          return std::format("switch_stuck {} {} {}", AXIS_WORDS.at(core::index(value.axis)),
                             value.end == LimitEnd::LOW ? "low" : "high", state);
        }
        else if constexpr (std::is_same_v<Command, GpsFixCommand_t>)
        {
          return std::format("gps_fix {}", value.enabled ? "on" : "off");
        }
        else
        {
          std::string text{"sky"};
          for (const SkyTarget_t& target : value.targets)
          {
            std::format_to(std::back_inserter(text), " {} {} {} {}", target.azDeg, target.elDeg,
                           target.diameterDeg, target.level);
          }
          return text;
        }
      },
      command);
}

void applySimCommand(const SimCommand& command, uint64_t nowUs, Mount& mount, SimGpsStream& gps,
                     Sky* sky)
{
  std::visit(
      [&](const auto& value)
      {
        using Command = std::decay_t<decltype(value)>;
        if constexpr (std::is_same_v<Command, FeedbackLostCommand_t>)
        {
          mount.setFeedbackLost(nowUs, value.axis, value.lost);
        }
        else if constexpr (std::is_same_v<Command, SwitchStuckCommand_t>)
        {
          mount.setSwitchStuck(value.axis, value.end, value.pressed);
        }
        else if constexpr (std::is_same_v<Command, GpsFixCommand_t>)
        {
          gps.setFixEnabled(value.enabled);
        }
        else if (sky != nullptr)
        {
          sky->set(value.targets);
        }
      },
      command);
}

} // namespace sim
