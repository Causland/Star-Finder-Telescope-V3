/// @file
/// Encoding of wire messages, by nanopb.

#include "core/link/message_encoder.hpp"

#include <pb_encode.h>

#include <cstddef>
#include <optional>
#include <span>

namespace core
{

std::optional<std::size_t> encodeMessage(const pb_msgdesc_t& type, const void* message,
                                         std::span<std::byte> out, MessageFraming framing)
{
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): std::byte and uint8_t alias.
  auto* buffer{reinterpret_cast<pb_byte_t*>(out.data())};
  pb_ostream_t stream = pb_ostream_from_buffer(buffer, out.size());
  const unsigned int flags{framing == MessageFraming::LENGTH_PREFIXED ? PB_ENCODE_DELIMITED : 0U};
  if (!pb_encode_ex(&stream, &type, message, flags))
  {
    return std::nullopt;
  }
  return stream.bytes_written;
}

} // namespace core
