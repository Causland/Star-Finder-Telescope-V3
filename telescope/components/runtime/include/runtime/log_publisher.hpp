/// @file
/// Sends forwarded log lines to the connected ground station.

#pragma once

#include "core/log/log_forwarder.hpp"
#include "core/log/log_line.hpp"
#include "proto/log.pb.h"
#include "runtime/command_server.hpp"
#include "runtime/udp_sender.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace runtime
{

/// UDP port on the ground station that receives log lines.
inline constexpr uint16_t LOG_PORT{8002};

/// The log forwarder's sink: one `LogLine` datagram per line, to the current command client.
///
/// Fire and forget: a line is sent best effort and nothing is kept. With no client connected,
/// nothing is sent. Used by the task that runs the network loop, from `LogForwarder::step`. Not
/// thread-safe; no heap.
class LogPublisher final : public core::LogSink
{
public:
  /// Create a publisher. The server and sender must outlive it.
  ///
  /// @param[in] server knows the command client's address.
  /// @param[in] sender the UDP socket, already open.
  /// @param[in] port the ground station's UDP port.
  LogPublisher(const CommandServer& server, UdpSender& sender, uint16_t port = LOG_PORT);

  /// Encode a line and send it to the current client; send nothing if there is none.
  ///
  /// @param[in] line the line.
  void send(const core::LogLine_t& line) override;

private:
  const CommandServer& m_server; ///< Knows the client's address.
  UdpSender& m_sender;           ///< UDP socket.
  uint16_t m_port;               ///< The ground station's UDP port.
  /// Encoded message; a member to keep it off the task's stack.
  std::array<std::byte, starfinder_LogLine_size> m_datagram{};
};

} // namespace runtime
