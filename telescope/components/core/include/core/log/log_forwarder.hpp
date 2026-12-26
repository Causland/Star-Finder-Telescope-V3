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

  /// Send one line, best effort. Must not block.
  ///
  /// @param[in] line the line to send.
  virtual void send(const LogLine_t& line) = 0;

protected:
  ~LogSink() = default;
};

/// Counts a lost-lines total that grows on another thread, but only the part that grew while the
/// link was up (`CONNECTED` or `SILENT`).
class UpLossCounter
{
public:
  /// Fold in the source's running total.
  ///
  /// @param[in] up the link is up.
  /// @param[in] total the source's lost lines since boot.
  void observe(bool up, uint32_t total)
  {
    if (up)
    {
      m_counted += total - m_seen;
    }
    m_seen = total;
  }

  /// @return lines lost while the link was up.
  [[nodiscard]] uint32_t count() const { return m_counted; }

private:
  uint32_t m_seen{};    ///< Total at the last `observe`.
  uint32_t m_counted{}; ///< Losses seen while up.
};

/// Fire and forget: lines are sent only while a command client exists, and nothing is stored.
///
/// Lines come from the platform's `LogSource` and from `push`, which always queues (dropping the
/// oldest when full). `step` sends queued lines, or with the link `DISCONNECTED` discards them;
/// so a line pushed just before the first `step` with a client is sent. `dropped()` counts only
/// lines lost while the link is up; lines discarded or overflowing while it is `DISCONNECTED`
/// are not counted. Not thread-safe: network task only.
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

  /// Fold in the event detectors' running drop total (their rings' overflow since boot). Call
  /// once per pass, with the same link as `step`.
  ///
  /// @param[in] link current link state.
  /// @param[in] total events the detectors dropped since boot.
  void observeEventDrops(LinkState link, uint32_t total);

  /// @return lines lost while the link was up (`CONNECTED` or `SILENT`): dropped from a full
  /// queue, lost by the source, or dropped by the event rings (`observeEventDrops`).
  [[nodiscard]] uint32_t dropped() const;

  /// @return lines waiting in the queue.
  [[nodiscard]] std::size_t depth() const;

private:
  /// Move all of the source's lines into the queue.
  void drainSource();

  /// Add a line, dropping the oldest if the queue is full. Applies the level filter.
  ///
  /// @param[in] line the line.
  void enqueue(const LogLine_t& line);

  LogSource& m_source;                            ///< Captured platform log output.
  LogLevel m_minLevel;                            ///< Least severe level forwarded.
  uint32_t m_linesPerStep;                        ///< Send limit per step.
  std::array<LogLine_t, LOG_QUEUE_LINES> m_queue; ///< Ring of waiting lines.
  std::size_t m_head{};                           ///< Index of the oldest line.
  std::size_t m_count{};                          ///< Lines waiting.
  bool m_linkUp{};                                ///< Link state at the last `step`.
  uint32_t m_queueDrops{};                        ///< Lines dropped from a full queue, link up.
  UpLossCounter m_sourceLoss;                     ///< Source losses while the link was up.
  UpLossCounter m_eventLoss;                      ///< Event-ring drops while the link was up.
};

} // namespace core
