/// @file
/// The UDP sender over BSD sockets.

#include "runtime/udp_sender.hpp"

#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <span>

namespace runtime
{

namespace
{

#ifdef __linux__
/// Socket type flag that makes a new socket close-on-exec, so a re-exec'd simulator does
/// not inherit it. lwIP has no `exec`, so it needs none.
constexpr int CLOSE_ON_EXEC{SOCK_CLOEXEC};
#else
constexpr int CLOSE_ON_EXEC{0};
#endif

} // namespace

UdpSender::~UdpSender()
{
  if (m_fd >= 0)
  {
    close(m_fd);
  }
}

std::expected<void, int> UdpSender::open()
{
  if (m_fd >= 0)
  {
    return std::unexpected{EISCONN};
  }
  m_fd = socket(AF_INET, SOCK_DGRAM | CLOSE_ON_EXEC, 0);
  if (m_fd < 0)
  {
    return std::unexpected{errno};
  }
  return {};
}

// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): address then port, as in the sockets API.
void UdpSender::send(uint32_t address, uint16_t port, std::span<const std::byte> bytes)
{
  sockaddr_in to{};
  to.sin_family = AF_INET;
  to.sin_addr.s_addr = htonl(address);
  to.sin_port = htons(port);
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): BSD sockets API.
  const auto* destination{reinterpret_cast<const sockaddr*>(&to)};
  const ssize_t sent{
      sendto(m_fd, bytes.data(), bytes.size(), MSG_DONTWAIT, destination, sizeof(to))};
  if (sent < 0)
  {
    ++m_drops;
    return;
  }
  m_bytesOut += static_cast<uint64_t>(sent);
}

uint64_t UdpSender::bytesOut() const
{
  return m_bytesOut;
}

uint32_t UdpSender::drops() const
{
  return m_drops;
}

} // namespace runtime
