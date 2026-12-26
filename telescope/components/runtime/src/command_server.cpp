#include "runtime/command_server.hpp"

#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cassert>
#include <cerrno>

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0 // lwIP raises no SIGPIPE
#endif

namespace runtime
{

namespace
{

#ifdef __linux__
/// Socket type flag that makes a new socket close-on-exec, so a re-exec'd simulator does
/// not inherit it and can bind the same port again. lwIP has no `exec`, so it needs none.
constexpr int CLOSE_ON_EXEC{SOCK_CLOEXEC};
#else
constexpr int CLOSE_ON_EXEC{0};
#endif

/// Accepts a pending connection, close-on-exec where the platform has `exec`.
/// @param[in] listenFd the listening socket.
/// @param[out] peer the client's address.
/// @param[in,out] len the size of `peer`.
/// @return the new socket, or -1.
int acceptCloseOnExec(int listenFd, sockaddr* peer, socklen_t* len)
{
#ifdef __linux__
  return accept4(listenFd, peer, len, CLOSE_ON_EXEC);
#else
  return accept(listenFd, peer, len);
#endif
}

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

} // namespace

CommandServer::~CommandServer()
{
  closeClient();
  if (m_listenFd >= 0)
  {
    close(m_listenFd);
  }
}

std::expected<void, int> CommandServer::listen(uint16_t port)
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

// cppcheck-suppress unusedFunction ; used by the host tests, so unused in the firmware build.
uint16_t CommandServer::port() const
{
  return m_port;
}

void CommandServer::wait(int timeoutMs) const
{
  if (m_listenFd < 0)
  {
    return;
  }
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

bool CommandServer::acceptPending()
{
  if (m_listenFd < 0)
  {
    return false;
  }
  sockaddr_in peer{};
  socklen_t len{sizeof(peer)};
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): BSD sockets API.
  const int fd{acceptCloseOnExec(m_listenFd, reinterpret_cast<sockaddr*>(&peer), &len)};
  if (fd < 0)
  {
    return false;
  }
  if (!setNonBlocking(fd))
  {
    close(fd);
    return false;
  }
  // Responses are small and pipelined: without this, Nagle plus a client's delayed ACK
  // stalls each one by ~200 ms. Failure only costs latency, so it is ignored.
  const int noDelay{1};
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &noDelay, sizeof(noDelay));
  closeClient();
  m_clientFd = fd;
  m_clientAddress = ntohl(peer.sin_addr.s_addr);
  return true;
}

std::optional<std::size_t> CommandServer::receive(std::span<std::byte> buffer)
{
  if (m_clientFd < 0)
  {
    return std::nullopt;
  }
  if (buffer.empty())
  {
    return std::size_t{0}; // recv would return 0, which means EOF
  }
  const ssize_t n{recv(m_clientFd, buffer.data(), buffer.size(), 0)};
  if (n > 0)
  {
    m_bytesIn += static_cast<uint64_t>(n);
    return static_cast<std::size_t>(n);
  }
  if (n < 0 && wouldBlock(errno))
  {
    return std::size_t{0};
  }
  closeClient(); // EOF (0) or hard error
  return std::nullopt;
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
  if (m_clientFd < 0 || !sending())
  {
    return;
  }
  const ssize_t n{send(m_clientFd, std::span<const std::byte>{m_out}.subspan(m_outSent).data(),
                       m_outLength - m_outSent, MSG_NOSIGNAL)};
  if (n > 0)
  {
    m_outSent += static_cast<std::size_t>(n);
    m_bytesOut += static_cast<uint64_t>(n);
  }
  else if (n < 0 && !wouldBlock(errno))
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
  return m_clientFd >= 0;
}

void CommandServer::closeClient()
{
  if (m_clientFd >= 0)
  {
    close(m_clientFd);
    m_clientFd = -1;
  }
  m_outLength = 0;
  m_outSent = 0;
}

std::optional<uint32_t> CommandServer::clientAddress() const
{
  if (m_clientFd < 0)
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
