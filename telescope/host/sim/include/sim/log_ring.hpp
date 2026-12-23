/// @file
/// The simulator's log source: a bounded buffer of lines written by any thread.

#pragma once

#include "core/hw/log_source.hpp"
#include "core/log/log_line.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <span>
#include <string_view>

namespace sim
{

/// Lines the ring holds before it drops new ones.
inline constexpr std::size_t LOG_RING_LINES{64};

/// Holds the simulator's own log lines until the network thread drains them into the log
/// forwarder. The host counterpart of the ESP32's captured `esp_log` output.
///
/// Writers never wait for the network thread: when the ring is full the new line is dropped and
/// counted (`lost`). Thread-safe.
class LogRing final : public core::LogSource
{
public:
  /// Add a line; thread-safe. Dropped and counted if the ring is full.
  ///
  /// @param[in] level severity.
  /// @param[in] text the text, with the level and time already in it if wanted.
  void write(core::LogLevel level, std::string_view text);

  std::size_t drain(std::span<core::LogLine_t> out) override;

  [[nodiscard]] uint32_t lost() const override;

private:
  mutable std::mutex m_lock;                           ///< Guards everything below.
  std::array<core::LogLine_t, LOG_RING_LINES> m_lines; ///< Ring of waiting lines.
  std::size_t m_head{};                                ///< Index of the oldest line.
  std::size_t m_count{};                               ///< Lines waiting.
  uint32_t m_lost{};                                   ///< Lines dropped because the ring was full.
};

} // namespace sim
