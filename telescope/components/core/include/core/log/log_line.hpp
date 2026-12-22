/// @file
/// One log line: a level and a bounded piece of text.

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace core
{

/// How serious a log line is; the more severe levels have the smaller values.
enum class LogLevel : uint8_t
{
  ERROR,
  WARN,
  INFO,
  DEBUG,
  VERBOSE,
};

/// Longest text a log line carries, in bytes; longer text is truncated.
inline constexpr std::size_t LOG_TEXT_MAX{199};

/// One log line, in fixed storage.
struct LogLine_t
{
  LogLevel level{LogLevel::INFO};        ///< Severity.
  std::array<char, LOG_TEXT_MAX> text{}; ///< Text, not null-terminated; use `length`.
  std::size_t length{};                  ///< Bytes of `text` in use.
  bool truncated{};                      ///< The original text was longer than `LOG_TEXT_MAX`.
};

/// Get the one-letter tag for a level.
///
/// @param[in] level the level.
/// @return `E`, `W`, `I`, `D` or `V`.
[[nodiscard]] char levelLetter(LogLevel level);

/// Build a log line, dropping trailing newline and carriage-return characters and truncating
/// the text to `LOG_TEXT_MAX` bytes.
///
/// @param[in] level severity of the line.
/// @param[in] text the text.
/// @return the line; `truncated` is set if bytes were cut off (a trailing newline is not a cut).
[[nodiscard]] LogLine_t makeLogLine(LogLevel level, std::string_view text);

} // namespace core
