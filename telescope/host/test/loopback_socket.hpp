/// @file
/// Loopback sockets for the tests of the servers and senders.

#pragma once

#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace test
{

/// This machine's address.
inline constexpr const char* LOCALHOST{"127.0.0.1"};

/// Upper bound on any wait for a socket in these tests; reaching it is a failure, not a pass.
inline constexpr std::chrono::seconds FAILURE_BOUND{5};

/// A loopback socket address.
///
/// @param[in] host the IPv4 address.
/// @param[in] port the port; 0 picks a free one when bound.
///
/// @return the address.
inline sockaddr_in addressOf(const char* host, uint16_t port)
{
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  inet_pton(AF_INET, host, &addr.sin_addr);
  return addr;
}

/// A blocking IPv4 socket, closed on destruction. Reads time out after `FAILURE_BOUND`, so a
/// test fails instead of hanging.
class Socket
{
public:
  /// Open a socket and bind it.
  ///
  /// @param[in] type `SOCK_STREAM` or `SOCK_DGRAM`.
  /// @param[in] host the IPv4 address to bind.
  /// @param[in] port the port to bind; 0 picks a free one.
  explicit Socket(int type, const char* host = LOCALHOST, uint16_t port = 0)
      : m_fd{socket(AF_INET, type, 0)}
  {
    if (m_fd < 0)
    {
      ADD_FAILURE() << "no socket";
      return;
    }
    setReadTimeout(FAILURE_BOUND);
    const sockaddr_in addr{addressOf(host, port)};
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): BSD sockets API.
    EXPECT_EQ(bind(m_fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)), 0);
  }
  Socket(const Socket&) = delete;
  Socket& operator=(const Socket&) = delete;
  Socket(Socket&&) = delete;
  Socket& operator=(Socket&&) = delete;
  ~Socket() { hangUp(); }

  /// Connect to a server on `LOCALHOST`.
  ///
  /// @param[in] port the server's port.
  ///
  /// @return true once connected.
  [[nodiscard]] bool connectTo(uint16_t port) const
  {
    const sockaddr_in addr{addressOf(LOCALHOST, port)};
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): BSD sockets API.
    return connect(m_fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) == 0;
  }

  /// Limit how long a read waits.
  ///
  /// @param[in] timeout the longest wait.
  void setReadTimeout(std::chrono::milliseconds timeout) const
  {
    const timeval value{.tv_sec = static_cast<time_t>(timeout.count() / 1000),
                        .tv_usec = static_cast<suseconds_t>((timeout.count() % 1000) * 1000)};
    setsockopt(m_fd, SOL_SOCKET, SO_RCVTIMEO, &value, sizeof(value));
  }

  /// Close the socket now.
  void hangUp()
  {
    if (m_fd >= 0)
    {
      close(m_fd);
      m_fd = -1;
    }
  }

  /// @return the bound port.
  [[nodiscard]] uint16_t port() const
  {
    sockaddr_in addr{};
    socklen_t len{sizeof(addr)};
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): BSD sockets API.
    EXPECT_EQ(getsockname(m_fd, reinterpret_cast<sockaddr*>(&addr), &len), 0);
    return ntohs(addr.sin_port);
  }

  /// @return the descriptor.
  [[nodiscard]] int fd() const { return m_fd; }

private:
  int m_fd; ///< Socket descriptor; -1 once closed.
};

/// A TCP client connected to a server on `LOCALHOST`, disconnected on destruction.
class TcpClient
{
public:
  /// @param[in] port the server's port.
  explicit TcpClient(uint16_t port) { connected = m_socket.connectTo(port); }
  TcpClient(const TcpClient&) = delete;
  TcpClient& operator=(const TcpClient&) = delete;
  TcpClient(TcpClient&&) = delete;
  TcpClient& operator=(TcpClient&&) = delete;
  ~TcpClient() { hangUp(); }

  /// Send all of `bytes`.
  ///
  /// @param[in] bytes the bytes.
  void send(std::span<const std::byte> bytes) const
  {
    EXPECT_EQ(::send(fd(), bytes.data(), bytes.size(), MSG_NOSIGNAL),
              static_cast<ssize_t>(bytes.size()));
  }

  /// Read what has arrived, waiting for the first byte.
  ///
  /// @param[out] buffer the buffer to fill from its start.
  ///
  /// @return the bytes read; 0 once the server closed the connection; -1 on an error.
  [[nodiscard]] ssize_t read(std::span<std::byte> buffer) const
  {
    return recv(fd(), buffer.data(), buffer.size(), 0);
  }

  /// Read exactly `count` bytes, or fewer if the server closes or `FAILURE_BOUND` passes.
  ///
  /// @param[in] count the number of bytes to read.
  ///
  /// @return the bytes read.
  [[nodiscard]] std::vector<std::byte> receive(std::size_t count) const
  {
    std::vector<std::byte> bytes(count);
    const ssize_t n{recv(fd(), bytes.data(), count, MSG_WAITALL)};
    bytes.resize(n > 0 ? static_cast<std::size_t>(n) : 0);
    return bytes;
  }

  /// Wait until the server closes the connection or `FAILURE_BOUND` passes.
  ///
  /// @return true if the server closed it.
  [[nodiscard]] bool closedByServer() const
  {
    std::byte byte{};
    const ssize_t n{recv(fd(), &byte, 1, 0)};
    return n == 0 || (n < 0 && errno == ECONNRESET);
  }

  /// Limit how long a read waits.
  ///
  /// @param[in] timeout the longest wait.
  void setReadTimeout(std::chrono::milliseconds timeout) const { m_socket.setReadTimeout(timeout); }

  /// Close the socket now.
  void hangUp() { m_socket.hangUp(); }

  /// @return the descriptor.
  [[nodiscard]] int fd() const { return m_socket.fd(); }

  bool connected{}; ///< Whether connecting succeeded.

private:
  Socket m_socket{SOCK_STREAM}; ///< The connection.
};

} // namespace test
