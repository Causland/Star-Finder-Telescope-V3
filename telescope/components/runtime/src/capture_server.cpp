/// @file
/// Socket shell of the camera: the capture TCP channel and the live-view datagrams.

#include "runtime/capture_server.hpp"

#include <fcntl.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0 // lwIP raises no SIGPIPE
#endif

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
/// @return true on success.
bool setNonBlocking(int fd)
{
  const int flags{fcntl(fd, F_GETFL, 0)};
  return flags >= 0 && fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}

/// @return true if `err` means "try again later".
bool wouldBlock(int err)
{
  return err == EAGAIN || err == EWOULDBLOCK || err == EINTR;
}

/// Accepts a pending connection, close-on-exec where the platform has `exec`.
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

CaptureServer::CaptureServer(UdpSender& sender, uint16_t liveViewPort)
    : m_sender{sender}, m_liveViewPort{liveViewPort}
{
}

CaptureServer::~CaptureServer()
{
  closeClient();
  if (m_listenFd >= 0)
  {
    close(m_listenFd);
  }
}

std::expected<void, int> CaptureServer::listen(uint16_t port)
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

uint16_t CaptureServer::port() const
{
  return m_port;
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
  if (m_listenFd < 0)
  {
    return false;
  }
  // A client already pending is kept: it may be this photo's, connected before this step.
  closeClient();
  m_armed = true;
  return true;
}

bool CaptureServer::captureConnected()
{
  if (m_listenFd < 0)
  {
    return false;
  }
  if (!m_armed)
  {
    refusePending();
    return false;
  }
  for (;;)
  {
    const int fd{acceptCloseOnExec(m_listenFd)};
    if (fd < 0)
    {
      break;
    }
    if (m_clientFd >= 0 || !setNonBlocking(fd))
    {
      close(fd);
      continue;
    }
    m_clientFd = fd;
  }
  return m_clientFd >= 0;
}

bool CaptureServer::sendCapture(std::span<const std::byte> bytes)
{
  if (m_clientFd < 0)
  {
    return false;
  }
  using Clock = std::chrono::steady_clock;
  const auto deadline{Clock::now() + std::chrono::milliseconds{CAPTURE_SEND_TIMEOUT_MS}};
  while (!bytes.empty())
  {
    const ssize_t n{send(m_clientFd, bytes.data(), bytes.size(), MSG_NOSIGNAL)};
    if (n > 0)
    {
      bytes = bytes.subspan(static_cast<std::size_t>(n));
      continue;
    }
    if (n < 0 && wouldBlock(errno))
    {
      const auto left{
          std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now())};
      if (left.count() > 0 && waitWritable(static_cast<int>(left.count())))
      {
        continue;
      }
    }
    closeClient(); // hung up, failed, or stalled past the timeout
    return false;
  }
  return true;
}

void CaptureServer::closeCapture()
{
  closeClient();
  m_armed = false;
  if (m_listenFd >= 0)
  {
    refusePending();
  }
}

void CaptureServer::refusePending() const
{
  for (int fd{acceptCloseOnExec(m_listenFd)}; fd >= 0; fd = acceptCloseOnExec(m_listenFd))
  {
    close(fd);
  }
}

bool CaptureServer::waitWritable(int timeoutMs) const
{
  fd_set writeSet;
  FD_ZERO(&writeSet);
  FD_SET(m_clientFd, &writeSet);
  timeval timeout{};
  timeout.tv_sec = timeoutMs / 1000;
  timeout.tv_usec = static_cast<suseconds_t>(timeoutMs % 1000) * 1000;
  return select(m_clientFd + 1, nullptr, &writeSet, nullptr, &timeout) > 0;
}

void CaptureServer::closeClient()
{
  if (m_clientFd >= 0)
  {
    close(m_clientFd);
    m_clientFd = -1;
  }
}

} // namespace runtime
