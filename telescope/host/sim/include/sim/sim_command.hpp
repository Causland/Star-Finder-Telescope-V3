/// @file
/// The simulator's runtime commands: faults injected into the simulated hardware, from the
/// scenario file's events or from lines on standard input.

#pragma once

#include "core/axis_id.hpp"
#include "sim/gps_stream.hpp"
#include "sim/mount.hpp"
#include "sim/sky.hpp"

#include <cstdint>
#include <expected>
#include <optional>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace sim
{

/// `feedback_lost <az|el|focus> <on|off>`: stop or restore an axis's feedback signal.
struct FeedbackLostCommand_t
{
  core::AxisId axis{}; ///< The axis.
  bool lost{};         ///< True to stop the signal, false to restore it.
};

/// `switch_stuck <el|focus> <low|high> <pressed|released|off>`: make a limit switch read a
/// fixed value, or read the axis again (`off`).
struct SwitchStuckCommand_t
{
  core::AxisId axis{};         ///< The axis: elevation or focus.
  LimitEnd end{};              ///< The switch's end.
  std::optional<bool> pressed; ///< What the switch reads from now on, or none for the axis.
};

/// `gps_fix <on|off>`: take the receiver's fix away, or let it fix again.
struct GpsFixCommand_t
{
  bool enabled{}; ///< False for no fix from now on, true to allow it again.
};

/// `sky [<az> <el> <diameter> <level>]...`: what is in the sky from now on, four numbers for each
/// target as in `SkyTarget_t`. Nothing after `sky` is an empty sky.
struct SkyCommand_t
{
  std::vector<SkyTarget_t> targets; ///< Everything in the sky.
};

/// One runtime command.
using SimCommand =
    std::variant<FeedbackLostCommand_t, SwitchStuckCommand_t, GpsFixCommand_t, SkyCommand_t>;

/// Parse one command. Words are separated by spaces or tabs; leading and trailing blanks are
/// ignored.
///
/// @param[in] text the command, such as `feedback_lost el on`.
///
/// @return the command, or why it is not one.
[[nodiscard]] std::expected<SimCommand, std::string> parseSimCommand(std::string_view text);

/// @param[in] command a command.
/// @return its text in the syntax `parseSimCommand` reads, words separated by one space.
[[nodiscard]] std::string simCommandText(const SimCommand& command);

/// Apply a command to the simulated hardware.
///
/// @param[in] command the command.
/// @param[in] nowUs the telescope time, in µs.
/// @param[in,out] mount the mount.
/// @param[in,out] gps the GPS receiver.
/// @param[in,out] sky the sky, or null to ignore what is said of it.
void applySimCommand(const SimCommand& command, uint64_t nowUs, Mount& mount, SimGpsStream& gps,
                     Sky* sky = nullptr);

} // namespace sim
