/// @file
/// Log line construction and the fire-and-forget log forwarder.

#include "core/log/log_forwarder.hpp"

#include <algorithm>

namespace core
{

char levelLetter(LogLevel level)
{
  switch (level)
  {
  case LogLevel::ERROR:
    return 'E';
  case LogLevel::WARN:
    return 'W';
  case LogLevel::INFO:
    return 'I';
  case LogLevel::DEBUG:
    return 'D';
  case LogLevel::VERBOSE:
    return 'V';
  }
  return '?';
}

LogLine_t makeLogLine(LogLevel level, std::string_view text)
{
  while (!text.empty() && (text.back() == '\n' || text.back() == '\r'))
  {
    text.remove_suffix(1);
  }
  std::size_t keep = std::min(text.size(), LOG_TEXT_MAX);
  // Never cut a UTF-8 sequence: back off to the code-point boundary before the cut.
  while (keep < text.size() && keep > 0 &&
         (static_cast<unsigned char>(text.at(keep)) & 0xC0U) == 0x80U)
  {
    --keep;
  }
  LogLine_t line{
      .level = level, .text = {}, .length = keep, .truncated = text.size() > LOG_TEXT_MAX};
  std::copy_n(text.begin(), line.length, line.text.begin());
  return line;
}

LogForwarder::LogForwarder(LogSource& source, LogLevel minLevel, uint32_t linesPerStep)
    : m_source(source), m_minLevel(minLevel), m_linesPerStep(linesPerStep)
{
}

void LogForwarder::push(const LogLine_t& line)
{
  drainSource();
  enqueue(line);
}

void LogForwarder::step(LinkState link, LogSink& sink)
{
  m_linkUp = link != LinkState::DISCONNECTED;
  drainSource();
  m_sourceLoss.observe(m_linkUp, m_source.lost());
  if (!m_linkUp)
  {
    m_head = 0;
    m_count = 0;
    return;
  }
  for (uint32_t sent = 0; sent < m_linesPerStep && m_count > 0; ++sent)
  {
    sink.send(m_queue.at(m_head));
    m_head = (m_head + 1) % LOG_QUEUE_LINES;
    --m_count;
  }
}

void LogForwarder::observeEventDrops(LinkState link, uint32_t total)
{
  m_eventLoss.observe(link != LinkState::DISCONNECTED, total);
}

uint32_t LogForwarder::dropped() const
{
  return m_queueDrops + m_sourceLoss.count() + m_eventLoss.count();
}

// cppcheck-suppress unusedFunction ; used by the host tests, so unused in the firmware build.
std::size_t LogForwarder::depth() const
{
  return m_count;
}

void LogForwarder::drainSource()
{
  constexpr std::size_t BATCH{4};
  std::array<LogLine_t, BATCH> batch;
  std::size_t got{};
  do
  {
    got = m_source.drain(batch);
    for (std::size_t i = 0; i < got && i < BATCH; ++i)
    {
      enqueue(batch.at(i));
    }
  } while (got == BATCH);
}

void LogForwarder::enqueue(const LogLine_t& line)
{
  if (line.level > m_minLevel)
  {
    return;
  }
  if (m_count == LOG_QUEUE_LINES)
  {
    m_head = (m_head + 1) % LOG_QUEUE_LINES;
    --m_count;
    if (m_linkUp)
    {
      ++m_queueDrops;
    }
  }
  m_queue.at((m_head + m_count) % LOG_QUEUE_LINES) = line;
  ++m_count;
}

} // namespace core
