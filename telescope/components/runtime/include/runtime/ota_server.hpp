/// @file
/// Non-blocking TCP socket shell for the OTA image channel: one listener, one client.

#pragma once

#include "runtime/ota_service.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>

namespace runtime
{

/// Receives one firmware image at a time and feeds it to the OTA service.
///
/// @details
/// Accepts a client only while the session is receiving and no other client is held;
/// any other connection is accepted and closed at once. Closes the client when it hangs
/// up (the session then times out) or when the session stops receiving. Holds no other
/// logic. All sockets are non-blocking and close-on-exec. Run `poll` from one task.
class OtaServer
{
public:
  /// @param[in] service the session to feed; must outlive the server.
  explicit OtaServer(OtaService& service);
  OtaServer(const OtaServer&) = delete;
  OtaServer& operator=(const OtaServer&) = delete;
  OtaServer(OtaServer&&) = delete;
  OtaServer& operator=(OtaServer&&) = delete;
  /// Closes the client and the listener.
  ~OtaServer();

  /// Opens the listening socket on all IPv4 interfaces.
  ///
  /// @param[in] port TCP port; 0 picks a free one (see `port()`).
  /// @return nothing, or the `errno` of the failing call.
  [[nodiscard]] std::expected<void, int> listen(uint16_t port);

  /// Get the bound port.
  ///
  /// @return the bound port (0 before `listen`).
  [[nodiscard]] uint16_t port() const;

  /// Run one pass: wait for activity, accept or refuse clients, feed received bytes to the
  /// session, then run the session's deferred cleanup.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  /// @param[in] timeoutMs longest wait for socket activity, in ms.
  void poll(uint64_t nowUs, int timeoutMs);

private:
  /// Size of `m_buffer`, the most bytes read per pass.
  static constexpr std::size_t BUFFER_BYTES{4096};

  /// Block until the listener or client is readable, or the timeout expires.
  ///
  /// @param[in] timeoutMs the longest wait, in ms.
  void wait(int timeoutMs) const;

  /// Accept every pending connection; keep one if the session can take it.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  void acceptPending(uint64_t nowUs);

  /// Read what the client sent and pass it to the session; close on hang-up or error.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  void receive(uint64_t nowUs);

  /// Close the client, if any.
  void closeClient();

  OtaService& m_service;                          ///< The session fed.
  int m_listenFd{-1};                             ///< Listening socket, or -1.
  int m_clientFd{-1};                             ///< Client socket, or -1.
  uint16_t m_port{};                              ///< Bound port.
  std::array<std::byte, BUFFER_BYTES> m_buffer{}; ///< Received image bytes.
};

} // namespace runtime
