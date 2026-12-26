/// @file
/// The log publisher: client check, encoding, and sending.

#include "runtime/log_publisher.hpp"

#include "core/link/message_encoder.hpp"
#include "core/log/log_line.hpp"
#include "proto/log.pb.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace runtime
{

LogPublisher::LogPublisher(const CommandServer& server, UdpSender& sender, uint16_t port)
    : m_server{server}, m_sender{sender}, m_port{port}
{
}

/// @details
/// An encoding failure sends nothing. It cannot happen: the buffer holds the largest message,
/// and the text is at most `LOG_TEXT_MAX` bytes.
void LogPublisher::send(const core::LogLine_t& line)
{
  const std::optional<uint32_t> address{m_server.clientAddress()};
  if (!address)
  {
    return;
  }
  starfinder_LogLine message = starfinder_LogLine_init_zero;
  const std::size_t length{std::min(line.length, line.text.size())};
  std::copy_n(line.text.begin(), length, static_cast<char*>(message.text));
  message.truncated = line.truncated;

  if (const std::optional<std::size_t> size{
          core::encodeMessage(starfinder_LogLine_msg, &message, m_datagram)})
  {
    m_sender.send(*address, m_port, std::span<const std::byte>{m_datagram}.first(*size));
  }
}

} // namespace runtime
