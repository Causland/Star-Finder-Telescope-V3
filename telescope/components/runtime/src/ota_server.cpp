/// @file
/// Non-blocking TCP socket shell for the OTA image channel.

#include "runtime/ota_server.hpp"

#include "runtime/ota_service.hpp"

#include <fcntl.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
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

/// Puts a socket into non-blocking mode.
///
/// @param[in] fd the socket.
///
/// @return true on success.
bool setNonBlocking(int fd)
{
  const int flags{fcntl(fd, F_GETFL, 0)};
  return flags >= 0 && fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}

/// @param[in] err an `errno` value.
///
/// @return true if `err` means "try again later".
bool wouldBlock(int err)
{
  return err == EAGAIN || err == EWOULDBLOCK || err == EINTR;
}

/// Accepts a pending connection, close-on-exec where the platform has `exec`.
///
/// @param[in] listenFd the listening socket.
///
/// @return the new socket, or -1.
int acceptCloseOnExec(int listenFd)
{
#ifdef __linux__
  return accept4(listenFd, nullptr, nullptr, CLOSE_ON_EXEC);
#else
  return accept(listenFd, nullptr, nullptr);
#endif
}

} // namespace

OtaServer::OtaServer(OtaService& service) : m_service{service} {}

OtaServer::~OtaServer()
{
  closeClient();
  if (m_listenFd >= 0)
  {
    close(m_listenFd);
  }
}

std::expected<void, int> OtaServer::listen(uint16_t port)
{
  if (m_listenFd >= 0)
  {
    return std::unexpected{EISCONN};
  }
  const int fd{socket(AF_INET, SOCK_STREAM | CLOSE_ON_EXEC, 0)};
  if (fd < 0)
  {
    return std::unexpected{errno};
  }
  const int one{1};
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_ANY);
  addr.sin_port = htons(port);
  socklen_t len{sizeof(addr)};
  // NOLINTBEGIN(cppcoreguidelines-pro-type-reinterpret-cast): BSD sockets API.
  if (setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one)) != 0 ||
      bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0 ||
      ::listen(fd, 1) != 0 || !setNonBlocking(fd) ||
      getsockname(fd, reinterpret_cast<sockaddr*>(&addr), &len) != 0)
  // NOLINTEND(cppcoreguidelines-pro-type-reinterpret-cast)
  {
    const int err{errno};
    close(fd);
    return std::unexpected{err};
  }
  m_listenFd = fd;
  m_port = ntohs(addr.sin_port);
  return {};
}

// cppcheck-suppress unusedFunction ; used by the host, so unused in the firmware build.
uint16_t OtaServer::port() const
{
  return m_port;
}

// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): a time and a timeout, named so.
void OtaServer::poll(uint64_t nowUs, int timeoutMs)
{
  if (m_listenFd < 0)
  {
    return;
  }
  wait(timeoutMs);
  acceptPending(nowUs);
  receive(nowUs);
  if (m_clientFd >= 0 && !m_service.accepting())
  {
    closeClient();
  }
  m_service.service();
}

void OtaServer::wait(int timeoutMs) const
{
  fd_set readSet;
  FD_ZERO(&readSet);
  FD_SET(m_listenFd, &readSet);
  int maxFd{m_listenFd};
  if (m_clientFd >= 0)
  {
    FD_SET(m_clientFd, &readSet);
    maxFd = std::max(maxFd, m_clientFd);
  }
  timeval timeout{};
  timeout.tv_sec = timeoutMs / 1000;
  timeout.tv_usec = static_cast<suseconds_t>(timeoutMs % 1000) * 1000;
  select(maxFd + 1, &readSet, nullptr, nullptr, &timeout);
}

void OtaServer::acceptPending(uint64_t nowUs)
{
  for (;;)
  {
    const int fd{acceptCloseOnExec(m_listenFd)};
    if (fd < 0)
    {
      return;
    }
    if (m_clientFd >= 0 || !m_service.accepting() || !setNonBlocking(fd))
    {
      close(fd);
      continue;
    }
    m_clientFd = fd;
    if (!m_service.connected(nowUs))
    {
      closeClient();
    }
  }
}

void OtaServer::receive(uint64_t nowUs)
{
  if (m_clientFd < 0)
  {
    return;
  }
  const ssize_t n{recv(m_clientFd, m_buffer.data(), m_buffer.size(), 0)};
  if (n > 0)
  {
    m_service.data(nowUs, std::span<const std::byte>{m_buffer}.first(static_cast<std::size_t>(n)));
    return;
  }
  if (n < 0 && wouldBlock(errno))
  {
    return;
  }
  closeClient(); // EOF (0) or hard error; the session times out if the image is incomplete.
}

void OtaServer::closeClient()
{
  if (m_clientFd >= 0)
  {
    close(m_clientFd);
    m_clientFd = -1;
  }
}

} // namespace runtime
