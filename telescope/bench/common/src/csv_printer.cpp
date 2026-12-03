/// @file
/// The bench apps' line printer and CSV row schedule.

#include "bench/csv_printer.hpp"

#include "bench/bench.hpp"

#include <freertos/task.h>

#include <array>
#include <cstdarg>
#include <cstdio>
#include <optional>

namespace bench
{
namespace
{
/// One printed line.
using Line = std::array<char, 160>;

/// Lines the queue holds.
constexpr UBaseType_t QUEUE_DEPTH{64};
} // namespace

CsvPrinter::CsvPrinter(const char* header) : m_header{header} {}

void CsvPrinter::start()
{
  m_lines = xQueueCreate(QUEUE_DEPTH, sizeof(Line));
  configASSERT(m_lines);
  xTaskCreate(&CsvPrinter::task, "printer", 3072, this, 3, nullptr);
}

void CsvPrinter::addCommands(Console& console)
{
  console.add(*this, "stream", "Print CSV rows at a rate; 0 turns it off.", "<hz 0-100>",
              &CsvPrinter::cmdStream);
  console.add(*this, "status", "Print the CSV header and one row now.", "", &CsvPrinter::cmdStatus);
}

void CsvPrinter::post(const char* format, ...)
{
  Line line{};
  va_list args;
  va_start(args, format);
  std::vsnprintf(line.data(), line.size(), format, args);
  va_end(args);
  if (xQueueSend(m_lines, &line, 0) != pdTRUE)
  {
    m_dropped.fetch_add(1);
  }
}

bool CsvPrinter::rowDue()
{
  ++m_tick;
  const uint32_t every{m_streamEveryTicks.load()};
  return (every > 0 && m_tick % every == 0) || m_statusRequested.exchange(false);
}

int CsvPrinter::cmdStream(int argc, char** argv)
{
  const std::optional<uint32_t> hz{argc == 2 ? parseU32(argv[1]) : std::nullopt};
  if (!hz || *hz > LOOP_HZ)
  {
    std::printf("usage: stream <hz>, 0-%u\n", static_cast<unsigned>(LOOP_HZ));
    return 1;
  }
  if (*hz > 0)
  {
    post("%s", m_header);
  }
  m_streamEveryTicks.store(*hz == 0 ? 0 : LOOP_HZ / *hz);
  return 0;
}

int CsvPrinter::cmdStatus(int /*argc*/, char** /*argv*/)
{
  post("%s", m_header);
  m_statusRequested.store(true);
  return 0;
}

void CsvPrinter::task(void* context)
{
  auto& printer{*static_cast<CsvPrinter*>(context)};
  Line line{};
  for (;;)
  {
    if (xQueueReceive(printer.m_lines, &line, portMAX_DELAY) == pdTRUE)
    {
      std::fputs(line.data(), stdout);
    }
    if (const uint32_t dropped{printer.m_dropped.exchange(0)}; dropped > 0)
    {
      std::printf("# %u lines dropped\n", static_cast<unsigned>(dropped));
    }
  }
}

} // namespace bench
