/// @file
/// Log forwarder: queues log lines and hands them to a sink while a client is connected.

#pragma once

#include "core/hw/log_source.hpp"
#include "core/link_state.hpp"
#include "core/log/log_line.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace core
{

/// Lines the forwarder queue holds; when full the oldest line is dropped.
inline constexpr std::size_t LOG_QUEUE_LINES{64};

/// Where forwarded lines go (the network task's log socket).
class LogSink
{
public:
  LogSink() = default;
  LogSink(const LogSink&) = delete;
  LogSink& operator=(const LogSink&) = delete;
  LogSink(LogSink&&) = delete;
  LogSink& operator=(LogSink&&) = delete;
  virtual ~LogSink() = default;

  /// Send one line, best effort. Must not block.
  ///
  /// @param[in] line the line to send.
  virtual void send(const LogLine_t& line) = 0;
};

/// Fire and forget: lines are sent only while a command client exists, and nothing is stored.
///
/// Lines come from the platform's `LogSource` and from `push`, which always queues (dropping the
/// oldest and counting it when full). `step` sends queued lines, or with the link `DISCONNECTED`
/// discards them without counting them as dropped; so a line pushed just before the first
/// `step` with a client is sent. Not thread-safe: network task only.
class LogForwarder
{
public:
  /// @param[in] source the platform's captured log output; must outlive the forwarder.
  /// @param[in] minLevel least severe level to forward; less severe lines are ignored.
  /// @param[in] linesPerStep most lines sent per `step`.
  LogForwarder(LogSource& source, LogLevel minLevel, uint32_t linesPerStep);

  /// Add a formatted line, after any lines the source holds. Ignored below the minimum level.
  ///
  /// @param[in] line the line.
  void push(const LogLine_t& line);

  /// Move source lines into the queue and send up to `linesPerStep` of them.
  ///
  /// @param[in] link current link state; `DISCONNECTED` discards everything queued.
  /// @param[in] sink where to send lines.
  void step(LinkState link, LogSink& sink);

  /// @return lines lost: dropped from a full queue, plus `LogSource::lost()`.
  [[nodiscard]] uint32_t dropped() const;

  /// @return lines waiting in the queue.
  [[nodiscard]] std::size_t depth() const;

private:
  /// Move all of the source's lines into the queue.
  void drainSource();

  /// Add a line, dropping the oldest if the queue is full. Applies the level filter.
  void enqueue(const LogLine_t& line);

  LogSource& m_source;                            ///< Captured platform log output.
  LogLevel m_minLevel;                            ///< Least severe level forwarded.
  uint32_t m_linesPerStep;                        ///< Send limit per step.
  std::array<LogLine_t, LOG_QUEUE_LINES> m_queue; ///< Ring of waiting lines.
  std::size_t m_head{};                           ///< Index of the oldest line.
  std::size_t m_count{};                          ///< Lines waiting.
  uint32_t m_queueDrops{};                        ///< Lines dropped from a full queue.
};

} // namespace core
