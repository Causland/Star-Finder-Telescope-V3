/// @file
/// Non-blocking UDP socket for the streams to the ground station.

#pragma once

#include <cstddef>
#include <cstdint>
#include <expected>
#include <span>

namespace runtime
{

/// Sends best-effort datagrams and counts the ones that could not be sent.
///
/// Never blocks and never retries: a lost datagram is superseded by the next.
class UdpSender
{
public:
  UdpSender() = default;
  UdpSender(const UdpSender&) = delete;
  UdpSender& operator=(const UdpSender&) = delete;
  UdpSender(UdpSender&&) = delete;
  UdpSender& operator=(UdpSender&&) = delete;
  /// Closes the socket.
  ~UdpSender();

  /// Opens the socket. Call once, before the first `send`.
  ///
  /// @return nothing, or the `errno` of the failing call.
  [[nodiscard]] std::expected<void, int> open();

  /// Sends one datagram, or counts a drop if it cannot be sent at once.
  ///
  /// @param[in] address destination IPv4 address, in host byte order.
  /// @param[in] port destination port.
  /// @param[in] bytes the datagram.
  void send(uint32_t address, uint16_t port, std::span<const std::byte> bytes);

  /// @copydoc m_bytesOut
  [[nodiscard]] uint64_t bytesOut() const;

  /// @copydoc m_drops
  [[nodiscard]] uint32_t drops() const;

private:
  int m_fd{-1};          ///< Socket, or -1.
  uint64_t m_bytesOut{}; ///< Total bytes sent.
  uint32_t m_drops{};    ///< Datagrams that could not be sent, for any reason.
};

} // namespace runtime
