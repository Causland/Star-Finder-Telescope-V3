/// @file
/// Non-blocking TCP socket shell for the OTA image channel.

#include "runtime/ota_server.hpp"

#include "runtime/ota_service.hpp"

#include <span>
#include <utility>

namespace runtime
{

OtaServer::OtaServer(OtaService& service) : m_service{service} {}

std::expected<void, int> OtaServer::listen(uint16_t port)
{
  return m_listener.listen(port);
}

// cppcheck-suppress unusedFunction ; used by the host, so unused in the firmware build.
uint16_t OtaServer::port() const
{
  return m_listener.port();
}

// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): a time and a timeout, named so.
void OtaServer::poll(uint64_t nowUs, int timeoutMs)
{
  if (!m_listener.isOpen())
  {
    return;
  }
  m_listener.wait(m_client, timeoutMs);
  acceptPending(nowUs);
  receive(nowUs);
  if (!m_service.accepting())
  {
    m_client.close();
  }
  m_service.service();
}

void OtaServer::acceptPending(uint64_t nowUs)
{
  while (auto client{m_listener.accept()})
  {
    if (m_client.isOpen() || !m_service.accepting())
    {
      continue; // refused: it closes here
    }
    m_client = std::move(client->socket);
    if (!m_service.connected(nowUs))
    {
      m_client.close();
    }
  }
}

void OtaServer::receive(uint64_t nowUs)
{
  // A hang-up closes the client; the session times out if the image is incomplete.
  const auto received{m_client.receive(m_buffer)};
  if (received && *received > 0)
  {
    m_service.data(nowUs, std::span<const std::byte>{m_buffer}.first(*received));
  }
}

} // namespace runtime
