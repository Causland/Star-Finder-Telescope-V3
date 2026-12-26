/// @file
/// Non-blocking TCP sockets shared by the command, capture and OTA servers.

#pragma once

#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>

namespace runtime
{

/// Owns one connected, non-blocking TCP socket and closes it on destruction. Empty until a
/// `TcpListener` hands one out, and after `close`.
class TcpSocket
{
public:
  TcpSocket() = default;

  /// Take over an open socket.
  ///
  /// @param[in] fd the socket, already non-blocking, or -1 for none.
  explicit TcpSocket(int fd);
  TcpSocket(const TcpSocket&) = delete;
  TcpSocket& operator=(const TcpSocket&) = delete;

  /// Take over another object's socket, leaving it empty.
  ///
  /// @param[in,out] other the object to empty.
  TcpSocket(TcpSocket&& other) noexcept;

  /// Close the socket held, then take over another object's, leaving it empty.
  ///
  /// @param[in,out] other the object to empty.
  ///
  /// @return this object.
  TcpSocket& operator=(TcpSocket&& other) noexcept;

  /// Closes the socket.
  ~TcpSocket();

  /// Check whether a socket is held.
  ///
  /// @return true while a socket is held.
  [[nodiscard]] bool isOpen() const;

  /// Get the descriptor, for socket calls this class does not wrap.
  ///
  /// @return the descriptor, or -1.
  [[nodiscard]] int fd() const;

  /// Close the socket, if any.
  void close();

  /// Read whatever has arrived, without waiting. Closes the socket if the peer closed it or
  /// it failed.
  ///
  /// @param[out] buffer destination.
  ///
  /// @return bytes read (0 when nothing is waiting or `buffer` is empty); none if no socket is
  ///         held any more.
  [[nodiscard]] std::optional<std::size_t> receive(std::span<std::byte> buffer);

  /// Write what the socket's buffer takes now, without waiting. Closes the socket if the peer
  /// hung up or it failed.
  ///
  /// @param[in] bytes the bytes to send.
  ///
  /// @return bytes taken (0 when the buffer is full or `bytes` is empty); none if no socket is
  ///         held any more.
  [[nodiscard]] std::optional<std::size_t> send(std::span<const std::byte> bytes);

private:
  int m_fd{-1}; ///< The socket, or -1.
};

/// A client accepted by a `TcpListener`.
struct TcpClient
{
  TcpSocket socket;   ///< The connection.
  uint32_t address{}; ///< The client's IPv4 address, in host byte order.
};

/// Non-blocking, close-on-exec listening socket on all IPv4 interfaces.
class TcpListener
{
public:
  TcpListener() = default;
  TcpListener(const TcpListener&) = delete;
  TcpListener& operator=(const TcpListener&) = delete;
  TcpListener(TcpListener&&) = delete;
  TcpListener& operator=(TcpListener&&) = delete;
  /// Closes the socket.
  ~TcpListener() = default;

  /// Open the listening socket. Call once.
  ///
  /// @param[in] port TCP port; 0 picks a free one (see `port()`).
  ///
  /// @return nothing, or the `errno` of the failing call.
  [[nodiscard]] std::expected<void, int> listen(uint16_t port);

  /// Check whether `listen` succeeded.
  ///
  /// @return true once listening.
  [[nodiscard]] bool isOpen() const;

  /// Get the bound port.
  ///
  /// @return the bound port (0 before `listen`).
  [[nodiscard]] uint16_t port() const;

  /// Accept the next pending connection.
  ///
  /// @return the client; none when no connection is pending, or before `listen`.
  [[nodiscard]] std::optional<TcpClient> accept();

  /// Accept every pending connection and close it.
  void refusePending();

  /// Block until a connection is pending, the client is readable, or the timeout expires.
  /// Returns at once before `listen`.
  ///
  /// @param[in] client also waited for, while it is open.
  /// @param[in] timeoutMs longest wait, in ms.
  void wait(const TcpSocket& client, int timeoutMs) const;

private:
  TcpSocket m_socket; ///< The listening socket.
  uint16_t m_port{};  ///< Bound port.
};

} // namespace runtime
