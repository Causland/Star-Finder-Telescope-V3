/// @file
/// The bench apps' output: lines printed from a low-priority task, and CSV rows streamed at
/// a rate set on the console.

#pragma once

#include "bench/console.hpp"

#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include <atomic>
#include <cstdint>

namespace bench
{

/// Prints queued lines from its own task, so the control task never waits on the UART, and
/// decides which control ticks print a CSV row.
class CsvPrinter
{
public:
  /// Describe the printer; nothing runs until `start`.
  ///
  /// @param[in] header the CSV header, ending in a newline; must live for the whole program.
  explicit CsvPrinter(const char* header);

  /// Start the printer task. Call once, before anything is posted.
  void start();

  /// Register `stream <hz>` (print a row at a rate; 0 turns it off) and `status` (print the
  /// header and one row now).
  ///
  /// @param[in] console the console to register them with.
  void addCommands(Console& console);

  /// Format a line and queue it. Never blocks: a line that does not fit is dropped, and the
  /// printer reports the count.
  ///
  /// @param[in] format the `printf` format.
  void post(const char* format, ...) __attribute__((format(printf, 2, 3)));

  /// Whether this control tick prints a row: a streaming tick, or one `status` asked for.
  /// Call once per tick, from the control task.
  ///
  /// @return true when the row is due.
  [[nodiscard]] bool rowDue();

private:
  /// The `stream` command.
  ///
  /// @param[in] argc the argument count.
  /// @param[in] argv the arguments.
  ///
  /// @return 0, or 1 after printing usage.
  int cmdStream(int argc, char** argv);

  /// The `status` command.
  ///
  /// @return 0.
  int cmdStatus(int /*argc*/, char** /*argv*/);

  /// The printer task: prints each queued line and reports dropped ones.
  ///
  /// @param[in] context the printer.
  static void task(void* context);

  const char* m_header;                       ///< CSV header line.
  QueueHandle_t m_lines{};                    ///< Lines waiting for the printer.
  std::atomic<uint32_t> m_dropped{};          ///< Lines dropped since the last report.
  std::atomic<uint32_t> m_streamEveryTicks{}; ///< Print a row every N ticks; 0 is off.
  std::atomic<bool> m_statusRequested{};      ///< Print one row on the next tick.
  uint32_t m_tick{};                          ///< Ticks counted by `rowDue`.
};

} // namespace bench
