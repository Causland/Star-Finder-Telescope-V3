/// @file
/// The telemetry publisher: client check, link totals, and sending.

#include "runtime/telemetry_publisher.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace runtime
{

TelemetryPublisher::TelemetryPublisher(const CommandServer& server, core::Telemetry& telemetry,
                                       UdpSender& sender, const core::ConfigStore& config,
                                       uint16_t port)
    : m_server{server}, m_telemetry{telemetry}, m_sender{sender}, m_config{config}, m_port{port}
{
}

bool TelemetryPublisher::due(uint64_t nowUs)
{
  return m_server.hasClient() && m_telemetry.due(nowUs);
}

/// @details
/// An encoding failure sends nothing. It cannot happen: the buffer holds the largest message,
/// and the only string is always terminated.
void TelemetryPublisher::publish(const std::optional<core::ControlSnapshot_t>& control,
                                 core::LinkSnapshot_t link,
                                 const std::optional<core::GpsFix_t>& gps, uint32_t freeHeapBytes,
                                 uint32_t logLinesDropped, const core::OtaSnapshot_t& ota,
                                 const core::CameraSnapshot_t& camera)
{
  const std::optional<uint32_t> address{m_server.clientAddress()};
  if (!control || !address)
  {
    return;
  }
  link.bytesOut += m_sender.bytesOut();
  link.udpDrops = m_sender.drops();
  const std::span<const std::byte> bytes{
      core::encodeTelemetry(m_telemetry.assemble(*control, link, m_config.snapshot(), gps,
                                                 freeHeapBytes, logLinesDropped, ota, camera),
                            m_datagram)};
  if (!bytes.empty())
  {
    m_sender.send(*address, m_port, bytes);
  }
}

} // namespace runtime
