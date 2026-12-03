/// @file
/// Non-blocking TCP socket shell for the command channel: one listener, one client.

#pragma once

#include "core/link/framing.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>

namespace runtime
{

/// Default TCP port of the command channel.
inline constexpr uint16_t COMMAND_PORT{8000};

/// Listens for one ground-station client at a time and moves raw bytes in and out.
///
/// All sockets are non-blocking. A new connection replaces the previous client.
class CommandServer
{
public:
  CommandServer() = default;
  CommandServer(const CommandServer&) = delete;
  CommandServer& operator=(const CommandServer&) = delete;
  CommandServer(CommandServer&&) = delete;
  CommandServer& operator=(CommandServer&&) = delete;
  /// Closes the client and the listener.
  ~CommandServer();

  /// Opens the listening socket on all IPv4 interfaces.
  /// @param[in] port TCP port; 0 picks a free one (see `port()`).
  /// @return nothing, or the `errno` of the failing call.
  [[nodiscard]] std::expected<void, int> listen(uint16_t port);

  /// @return the bound port (0 before `listen`).
  [[nodiscard]] uint16_t port() const;

  /// Blocks until the listener or client has something to read, or the timeout expires.
  /// @param[in] timeoutMs maximum wait in milliseconds.
  void wait(int timeoutMs) const;

  /// Accepts a pending connection, closing the previous client first.
  /// @return true if a client was accepted.
  [[nodiscard]] bool acceptPending();

  /// Reads whatever the client has sent.
  /// @param[out] buffer destination.
  /// @return bytes read (0 when nothing is waiting); none if the client closed or failed, in
  ///         which case the client has been closed.
  [[nodiscard]] std::optional<std::size_t> receive(std::span<std::byte> buffer);

  /// Copies a frame into the output buffer. Precondition: `!sending()` and the frame fits
  /// in `core::MAX_RESPONSE_FRAME`.
  /// @param[in] bytes frame to send.
  void queue(std::span<const std::byte> bytes);

  /// Sends as much queued output as the socket accepts; a send error closes the client.
  void flush();

  /// @return true while queued output is not yet fully sent.
  [[nodiscard]] bool sending() const;

  /// @return true while a client is connected.
  [[nodiscard]] bool hasClient() const;

  /// Closes the client and drops any queued output.
  void closeClient();

  /// @return the client's IPv4 address in host byte order, if connected.
  [[nodiscard]] std::optional<uint32_t> clientAddress() const;

  /// @return total bytes received from clients.
  [[nodiscard]] uint64_t bytesIn() const;

  /// @return total bytes sent to clients.
  [[nodiscard]] uint64_t bytesOut() const;

private:
  int m_listenFd{-1};                                      ///< Listening socket, or -1.
  int m_clientFd{-1};                                      ///< Client socket, or -1.
  uint16_t m_port{};                                       ///< Bound port.
  uint32_t m_clientAddress{};                              ///< Client IPv4, host order.
  std::array<std::byte, core::MAX_RESPONSE_FRAME> m_out{}; ///< Queued output.
  std::size_t m_outLength{};                               ///< Valid bytes in `m_out`.
  std::size_t m_outSent{};                                 ///< Bytes of `m_out` already sent.
  uint64_t m_bytesIn{};                                    ///< Total bytes received.
  uint64_t m_bytesOut{};                                   ///< Total bytes sent.
};

} // namespace runtime
