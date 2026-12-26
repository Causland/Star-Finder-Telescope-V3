/// @file
/// Non-blocking TCP socket shell for the command channel.

#include "runtime/command_server.hpp"

#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>

#include <algorithm>
#include <cassert>
#include <utility>

namespace runtime
{

std::expected<void, int> CommandServer::listen(uint16_t port)
{
  return m_listener.listen(port);
}

// cppcheck-suppress unusedFunction ; used by the host tests, so unused in the firmware build.
uint16_t CommandServer::port() const
{
  return m_listener.port();
}

void CommandServer::wait(int timeoutMs) const
{
  m_listener.wait(m_client, timeoutMs);
}

bool CommandServer::acceptPending()
{
  auto client{m_listener.accept()};
  if (!client)
  {
    return false;
  }
  // Responses are small and pipelined: without this, Nagle plus a client's delayed ACK
  // stalls each one by ~200 ms. Failure only costs latency, so it is ignored.
  const int noDelay{1};
  setsockopt(client->socket.fd(), IPPROTO_TCP, TCP_NODELAY, &noDelay, sizeof(noDelay));
  closeClient();
  m_client = std::move(client->socket);
  m_clientAddress = client->address;
  return true;
}

std::optional<std::size_t> CommandServer::receive(std::span<std::byte> buffer)
{
  const auto received{m_client.receive(buffer)};
  if (received)
  {
    m_bytesIn += *received;
  }
  else
  {
    closeClient();
  }
  return received;
}

void CommandServer::queue(std::span<const std::byte> bytes)
{
  assert(!sending() && bytes.size() <= m_out.size());
  const std::size_t count{std::min(bytes.size(), m_out.size())};
  std::copy_n(bytes.begin(), count, m_out.begin());
  m_outLength = count;
  m_outSent = 0;
}

void CommandServer::flush()
{
  if (!m_client.isOpen() || !sending())
  {
    return;
  }
  const auto pending{std::span<const std::byte>{m_out}.first(m_outLength).subspan(m_outSent)};
  const auto sent{m_client.send(pending)};
  if (sent)
  {
    m_outSent += *sent;
    m_bytesOut += *sent;
  }
  else
  {
    closeClient();
  }
}

bool CommandServer::sending() const
{
  return m_outSent < m_outLength;
}

bool CommandServer::hasClient() const
{
  return m_client.isOpen();
}

void CommandServer::closeClient()
{
  m_client.close();
  m_outLength = 0;
  m_outSent = 0;
}

std::optional<uint32_t> CommandServer::clientAddress() const
{
  if (!m_client.isOpen())
  {
    return std::nullopt;
  }
  return m_clientAddress;
}

uint64_t CommandServer::bytesIn() const
{
  return m_bytesIn;
}

uint64_t CommandServer::bytesOut() const
{
  return m_bytesOut;
}

} // namespace runtime
