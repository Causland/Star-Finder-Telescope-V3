/// @file
/// Non-blocking TCP sockets over BSD socket calls.

#include "runtime/tcp_socket.hpp"

#include "close_on_exec.hpp"

#include <fcntl.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <utility>

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0 // lwIP raises no SIGPIPE
#endif

namespace runtime
{

namespace
{

/// Accepts a pending connection, close-on-exec where the platform has `exec`.
///
/// @param[in] listenFd the listening socket.
/// @param[out] peer the client's address.
///
/// @return the new socket, or -1.
// cppcheck-suppress constParameterReference ; `accept` writes the client's address to it.
int acceptCloseOnExec(int listenFd, sockaddr_in& peer)
{
  socklen_t length{sizeof(peer)};
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): BSD sockets API.
  auto* address{reinterpret_cast<sockaddr*>(&peer)};
#ifdef __linux__
  return accept4(listenFd, address, &length, CLOSE_ON_EXEC);
#else
  return accept(listenFd, address, &length);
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

TcpSocket::TcpSocket(int fd) : m_fd{fd} {}

TcpSocket::TcpSocket(TcpSocket&& other) noexcept : m_fd{std::exchange(other.m_fd, -1)} {}

TcpSocket& TcpSocket::operator=(TcpSocket&& other) noexcept
{
  if (this != &other)
  {
    close();
    m_fd = std::exchange(other.m_fd, -1);
  }
  return *this;
}

TcpSocket::~TcpSocket()
{
  close();
}

bool TcpSocket::isOpen() const
{
  return m_fd >= 0;
}

int TcpSocket::fd() const
{
  return m_fd;
}

void TcpSocket::close()
{
  if (m_fd >= 0)
  {
    ::close(m_fd);
    m_fd = -1;
  }
}

std::optional<std::size_t> TcpSocket::receive(std::span<std::byte> buffer)
{
  if (m_fd < 0)
  {
    return std::nullopt;
  }
  if (buffer.empty())
  {
    return std::size_t{0}; // recv would return 0, which means EOF
  }
  const ssize_t n{recv(m_fd, buffer.data(), buffer.size(), 0)};
  if (n > 0)
  {
    return static_cast<std::size_t>(n);
  }
  if (n < 0 && wouldBlock(errno))
  {
    return std::size_t{0};
  }
  close(); // EOF (0) or hard error
  return std::nullopt;
}

std::optional<std::size_t> TcpSocket::send(std::span<const std::byte> bytes)
{
  if (m_fd < 0)
  {
    return std::nullopt;
  }
  if (bytes.empty())
  {
    return std::size_t{0};
  }
  const ssize_t n{::send(m_fd, bytes.data(), bytes.size(), MSG_NOSIGNAL)};
  if (n >= 0)
  {
    return static_cast<std::size_t>(n);
  }
  if (wouldBlock(errno))
  {
    return std::size_t{0};
  }
  close(); // hung up or failed
  return std::nullopt;
}

std::expected<void, int> TcpListener::listen(uint16_t port)
{
  if (m_socket.isOpen())
  {
    return std::unexpected{EISCONN};
  }
  TcpSocket opened{socket(AF_INET, SOCK_STREAM | CLOSE_ON_EXEC, 0)};
  if (!opened.isOpen())
  {
    return std::unexpected{errno};
  }
  const int fd{opened.fd()};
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
    return std::unexpected{errno};
  }
  m_socket = std::move(opened);
  m_port = ntohs(addr.sin_port);
  return {};
}

bool TcpListener::isOpen() const
{
  return m_socket.isOpen();
}

uint16_t TcpListener::port() const
{
  return m_port;
}

std::optional<TcpClient> TcpListener::accept()
{
  while (m_socket.isOpen())
  {
    sockaddr_in peer{};
    TcpSocket accepted{acceptCloseOnExec(m_socket.fd(), peer)};
    if (!accepted.isOpen())
    {
      break;
    }
    if (setNonBlocking(accepted.fd()))
    {
      return TcpClient{.socket = std::move(accepted), .address = ntohl(peer.sin_addr.s_addr)};
    }
  }
  return std::nullopt;
}

void TcpListener::refusePending()
{
  while (accept())
  {
    // The accepted client is a temporary: it closes at once.
  }
}

void TcpListener::wait(const TcpSocket& client, int timeoutMs) const
{
  if (!m_socket.isOpen())
  {
    return;
  }
  fd_set readSet;
  FD_ZERO(&readSet);
  FD_SET(m_socket.fd(), &readSet);
  int maxFd{m_socket.fd()};
  if (client.isOpen())
  {
    FD_SET(client.fd(), &readSet);
    maxFd = std::max(maxFd, client.fd());
  }
  timeval timeout{};
  timeout.tv_sec = timeoutMs / 1000;
  timeout.tv_usec = static_cast<suseconds_t>(timeoutMs % 1000) * 1000;
  select(maxFd + 1, &readSet, nullptr, nullptr, &timeout);
}

} // namespace runtime
