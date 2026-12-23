/// @file
/// The simulator's log source.

#include "sim/log_ring.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <span>
#include <string_view>

namespace sim
{

void LogRing::write(core::LogLevel level, std::string_view text)
{
  const std::scoped_lock lock{m_lock};
  if (m_count == m_lines.size())
  {
    ++m_lost;
    return;
  }
  m_lines.at((m_head + m_count) % m_lines.size()) = core::makeLogLine(level, text);
  ++m_count;
}

std::size_t LogRing::drain(std::span<core::LogLine_t> out)
{
  const std::scoped_lock lock{m_lock};
  const std::size_t taken{std::min(out.size(), m_count)};
  for (std::size_t i{}; i < taken; ++i)
  {
    out[i] = m_lines.at(m_head);
    m_head = (m_head + 1) % m_lines.size();
  }
  m_count -= taken;
  return taken;
}

uint32_t LogRing::lost() const
{
  const std::scoped_lock lock{m_lock};
  return m_lost;
}

} // namespace sim
