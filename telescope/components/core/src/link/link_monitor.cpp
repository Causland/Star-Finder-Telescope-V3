/// @file
/// Link monitor: activity tracking and silence timeout.

#include "core/link/link_monitor.hpp"

namespace core
{

LinkMonitor::LinkMonitor(uint64_t silenceTimeoutUs) : m_silenceTimeoutUs(silenceTimeoutUs) {}

LinkState LinkMonitor::step(uint64_t nowUs, const LinkEvents_t& events)
{
  if (events.disconnected)
  {
    m_connected = false;
  }
  if (events.connected)
  {
    m_connected = true;
    m_lastActivityUs = nowUs;
    ++m_connections;
  }
  if (events.commandReceived && m_connected)
  {
    m_lastActivityUs = nowUs;
  }

  if (!m_connected)
  {
    return LinkState::DISCONNECTED;
  }
  return nowUs - m_lastActivityUs > m_silenceTimeoutUs ? LinkState::SILENT : LinkState::CONNECTED;
}

uint32_t LinkMonitor::connections() const
{
  return m_connections;
}

} // namespace core
