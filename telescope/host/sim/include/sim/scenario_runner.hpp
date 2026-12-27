/// @file
/// Applies the scenario's timed events and the runtime commands read from standard input.

#pragma once

#include "core/log/log_line.hpp"
#include "sim/clock.hpp"
#include "sim/gps_stream.hpp"
#include "sim/log_ring.hpp"
#include "sim/mount.hpp"
#include "sim/scenario.hpp"

#include <atomic>
#include <cstddef>
#include <cstdio>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace sim
{

/// From its own thread, applies each scenario event once the telescope time reaches it, and
/// each command line read from a file descriptor (standard input in `telescope-sim`) as it
/// arrives. Both use `parseSimCommand`'s syntax and `applySimCommand`.
///
/// Each applied command prints `event: <command>` on `out`, except `sky`, which comes every second;
/// a line that is not a command
/// prints `error: <why>` on `errors` and is ignored. End of input stops the reading, not the
/// events.
class ScenarioRunner
{
public:
  /// Describe the runner; nothing happens until `start`.
  ///
  /// @param[in] clock the telescope clock.
  /// @param[in,out] mount the mount commands apply to.
  /// @param[in,out] gps the GPS receiver commands apply to.
  /// @param[in] events the timed events, in time order.
  /// @param[in] inputFd the descriptor to read command lines from, or -1 for none. Not closed.
  /// @param[in] out where applied commands are logged.
  /// @param[in] errors where bad lines are reported.
  /// @param[in] logs where applied commands and bad lines are also sent as log lines, or null.
  /// @param[in,out] sky the sky `sky` commands apply to, or null.
  ///
  /// Everything referenced must outlive the runner.
  // NOLINTBEGIN(bugprone-easily-swappable-parameters): two streams, named.
  ScenarioRunner(const Clock& clock, Mount& mount, SimGpsStream& gps,
                 std::vector<ScenarioEvent_t> events, int inputFd, std::FILE* out,
                 std::FILE* errors, LogRing* logs = nullptr, Sky* sky = nullptr);
  // NOLINTEND(bugprone-easily-swappable-parameters)
  ScenarioRunner(const ScenarioRunner&) = delete;
  ScenarioRunner& operator=(const ScenarioRunner&) = delete;
  ScenarioRunner(ScenarioRunner&&) = delete;
  ScenarioRunner& operator=(ScenarioRunner&&) = delete;
  /// Stops the thread if it still runs.
  ~ScenarioRunner();

  /// Start the thread. Call once.
  void start();

  /// Ask the thread to stop, and wait for it (at most one poll interval).
  void stop();

private:
  /// Send a `sim:` line to the log ring, if there is one.
  ///
  /// @param[in] level severity.
  /// @param[in] text the text after `sim: `.
  void logToGround(core::LogLevel level, const std::string& text) const;

  /// The thread's loop; returns once `m_stopping` is set.
  void run();

  /// Read what input is ready and handle every complete line; at end of input, handle the
  /// last partial line and stop reading.
  void readInput();

  /// Parse and apply one line, logging the result. Blank lines are ignored.
  ///
  /// @param[in] line the line, without its line end.
  void handleLine(std::string_view line);

  /// Apply a command and say so, on `out` and in the log.
  ///
  /// @param[in] command the command.
  /// @param[in] nowUs the telescope time, in µs.
  void apply(const SimCommand& command, uint64_t nowUs);

  const Clock& m_clock;                  ///< Telescope time.
  Mount& m_mount;                        ///< The mount.
  SimGpsStream& m_gps;                   ///< The GPS receiver.
  std::vector<ScenarioEvent_t> m_events; ///< The timed events, in time order.
  std::size_t m_nextEvent{};             ///< Index of the next event not applied yet.
  int m_inputFd;                         ///< Command input, or -1 once ended or none.
  std::string m_pending;                 ///< Input read but not yet a complete line.
  std::FILE* m_out;                      ///< Log of applied commands.
  std::FILE* m_errors;                   ///< Report of bad lines.
  LogRing* m_logs;                       ///< Log lines for the ground station, or null.
  Sky* m_sky;                            ///< The sky, or null.
  std::atomic<bool> m_stopping;          ///< Set by `stop`; the thread returns when it sees it.
  std::thread m_thread;                  ///< Runs `run`.
};

} // namespace sim
