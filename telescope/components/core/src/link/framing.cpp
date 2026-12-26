/// @file
/// Length-prefixed message framing: varint parsing and nanopb encode/decode.

#include "core/link/framing.hpp"

#include "core/link/message_encoder.hpp"

#include <pb_decode.h>

#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>

namespace core
{
namespace
{

/// Views bytes as the unsigned chars nanopb expects.
///
/// @param[in] bytes the bytes.
/// @return the same memory as `pb_byte_t`.
const pb_byte_t* asPb(std::span<const std::byte> bytes)
{
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): std::byte and uint8_t alias.
  return reinterpret_cast<const pb_byte_t*>(bytes.data());
}

} // namespace

std::expected<std::optional<LengthPrefix_t>, FrameError>
parseLength(std::span<const std::byte> bytes)
{
  uint64_t length{};
  const std::size_t limit{bytes.size() < MAX_PREFIX_BYTES ? bytes.size() : MAX_PREFIX_BYTES};
  for (std::size_t i{}; i < limit; ++i)
  {
    const auto byte{static_cast<uint64_t>(bytes[i])};
    length |= (byte & 0x7FU) << (7U * i);
    if ((byte & 0x80U) == 0)
    {
      return LengthPrefix_t{.prefixBytes = i + 1, .length = length};
    }
  }
  if (limit == MAX_PREFIX_BYTES)
  {
    return std::unexpected{FrameError::BAD_LENGTH};
  }
  return std::nullopt;
}

std::optional<starfinder_Request> decodeRequest(std::span<const std::byte> payload)
{
  starfinder_Request request = starfinder_Request_init_zero;
  pb_istream_t stream = pb_istream_from_buffer(asPb(payload), payload.size());
  if (!pb_decode(&stream, &starfinder_Request_msg, &request))
  {
    return std::nullopt;
  }
  return request;
}

std::span<const std::byte> encodeResponse(const starfinder_Response& response,
                                          std::span<std::byte, MAX_RESPONSE_FRAME> out)
{
  const std::optional<std::size_t> size{
      encodeMessage(starfinder_Response_msg, &response, out, MessageFraming::LENGTH_PREFIXED)};
  return out.first(size.value_or(0));
}

} // namespace core
