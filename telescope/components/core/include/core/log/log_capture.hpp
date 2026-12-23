/// @file
/// Platform-independent part of capturing a platform's log output: parsing a raw formatted line
/// and a lock-free ring that any task may write to.

#pragma once

#include "core/hw/log_source.hpp"
#include "core/log/log_line.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace core
{

/// Longest raw line `LogCapture` stores, in bytes; callers format into a buffer of this size
/// and a longer line is cut (and flagged). It includes colour codes and the newline, so it
/// holds a little less text than `LOG_TEXT_MAX`.
inline constexpr std::size_t RAW_LOG_MAX{200};

/// Turn one formatted ESP-IDF style log line into a log line.
///
/// ANSI colour sequences (`ESC [ ... m`) are removed. A leading `E (123) tag: ` style prefix
/// sets the level from its letter (`E W I D V`); text without such a prefix is `INFO`. The text
/// keeps the prefix. Trailing newlines are dropped.
///
/// @param[in] raw the formatted line.
/// @param[in] rawTruncated the caller already cut `raw` short.
/// @return the line.
[[nodiscard]] LogLine_t parseLogLine(std::string_view raw, bool rawTruncated = false);

/// Slots in the capture ring; a power of two.
inline constexpr std::size_t LOG_CAPTURE_SLOTS{64};

/// Holds captured raw log lines until the network task drains them.
///
/// Any number of tasks may `push` at once, on any core, and `push` never blocks, allocates, or
/// parses: it copies the raw bytes into a slot, and when the ring is full the line is dropped
/// and counted. `drain` parses the lines (`parseLogLine`). One task at a time may `drain`.
class LogCapture final : public LogSource
{
public:
  LogCapture();

  /// Add a raw line, at most `RAW_LOG_MAX` bytes of it; never blocks. Dropped and counted if the
  /// ring is full.
  ///
  /// @param[in] raw the formatted line.
  /// @param[in] rawTruncated the caller already cut `raw` short.
  void push(std::string_view raw, bool rawTruncated = false);

  std::size_t drain(std::span<LogLine_t> out) override;

  [[nodiscard]] uint32_t lost() const override;

private:
  /// One ring slot; `sequence` tells producers and the consumer whose turn it is.
  struct Slot_t
  {
    /// `pos` when free for the producer at `pos`; `pos + 1` when full.
    std::atomic<std::size_t> sequence;
    std::array<char, RAW_LOG_MAX> raw{}; ///< The raw line while the slot is full.
    uint8_t length{};                    ///< Bytes of `raw` in use.
    bool truncated{};                    ///< The caller cut the line short.
  };

  std::array<Slot_t, LOG_CAPTURE_SLOTS> m_slots; ///< The ring.
  std::atomic<std::size_t> m_tail;               ///< Next position a producer claims.
  std::size_t m_head{};                          ///< Next position the consumer reads.
  std::atomic<uint32_t> m_lost;                  ///< Lines dropped because the ring was full.
};

} // namespace core
