/// @file
/// Socket shell of the camera: the capture TCP channel and the live-view datagrams.

#include "runtime/capture_server.hpp"

#include <utility>

namespace runtime
{

CaptureServer::CaptureServer(UdpSender& sender, uint16_t liveViewPort)
    : m_sender{sender}, m_liveViewPort{liveViewPort}
{
}

std::expected<void, int> CaptureServer::listen(uint16_t port)
{
  return m_listener.listen(port);
}

uint16_t CaptureServer::port() const
{
  return m_listener.port();
}

void CaptureServer::setLiveViewAddress(std::optional<uint32_t> address)
{
  m_liveViewAddress = address.value_or(0);
}

void CaptureServer::sendLiveView(std::span<const uint8_t> datagram)
{
  const uint32_t address{m_liveViewAddress};
  if (address == 0 || m_liveViewPort == 0)
  {
    return;
  }
  m_sender.send(address, m_liveViewPort, std::as_bytes(datagram));
}

bool CaptureServer::captureListening(uint32_t /*captureId*/)
{
  if (!m_listener.isOpen())
  {
    return false;
  }
  // A client already pending is kept: it may be this photo's, connected before this step.
  m_client.close();
  m_armed = true;
  return true;
}

bool CaptureServer::captureConnected()
{
  if (!m_armed)
  {
    return false;
  }
  if (!m_client.isOpen())
  {
    if (auto client{m_listener.accept()})
    {
      m_client = std::move(client->socket);
    }
  }
  if (m_client.isOpen())
  {
    m_listener.refusePending();
  }
  return m_client.isOpen();
}

std::optional<std::size_t> CaptureServer::sendCapture(std::span<const std::byte> bytes)
{
  return m_client.send(bytes);
}

void CaptureServer::closeCapture()
{
  m_client.close();
  m_armed = false;
  refuseCaptureClients();
}

void CaptureServer::refuseCaptureClients()
{
  m_listener.refusePending();
}

} // namespace runtime
