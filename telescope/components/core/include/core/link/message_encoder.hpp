/// @file
/// Encoding of wire messages into byte buffers.

#pragma once

#include <pb.h>

#include <cstddef>
#include <optional>
#include <span>

namespace core
{

/// How an encoded message is delimited.
enum class MessageFraming : bool
{
  NONE,            ///< The message alone, as in a datagram.
  LENGTH_PREFIXED, ///< A varint length first, as on a TCP stream.
};

/// Encode a wire message.
///
/// @param[in] type the message's descriptor, e.g. `starfinder_Telemetry_msg`.
/// @param[in] message a message of that type.
/// @param[out] out where to encode, from the start.
/// @param[in] framing whether a length goes first.
///
/// @return the bytes written, or none if the message does not fit or cannot be encoded.
[[nodiscard]] std::optional<std::size_t>
encodeMessage(const pb_msgdesc_t& type, const void* message, std::span<std::byte> out,
              MessageFraming framing = MessageFraming::NONE);

} // namespace core
