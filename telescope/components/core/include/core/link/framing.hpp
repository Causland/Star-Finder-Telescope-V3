/// @file
/// Length-prefixed message framing for the TCP command channel.

#pragma once

#include "proto/command.pb.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>

namespace core
{

/// Why a frame could not be read.
enum class FrameError : uint8_t
{
  BAD_LENGTH, ///< The length prefix never terminates within `MAX_PREFIX_BYTES`.
  TOO_LARGE   ///< The announced payload exceeds the decoder's limit.
};

/// Longest length prefix: a 64-bit varint.
inline constexpr std::size_t MAX_PREFIX_BYTES{10};

/// A parsed length prefix.
struct LengthPrefix_t
{
  std::size_t prefixBytes{}; ///< Bytes the prefix occupies.
  uint64_t length{};         ///< Payload length it announces.
};

/// Parses a varint length prefix from the start of `bytes`.
///
/// @param[in] bytes the buffered stream bytes.
/// @return the prefix; none while it is incomplete; `BAD_LENGTH` when `MAX_PREFIX_BYTES`
///         bytes pass with no terminator.
[[nodiscard]] std::expected<std::optional<LengthPrefix_t>, FrameError>
parseLength(std::span<const std::byte> bytes);

/// Splits a byte stream into length-prefixed frames, with fixed storage and no heap.
///
/// Usage: read into `space()`, `commit` the count, then call `next()` until it returns none.
///
/// @tparam MaxPayload largest payload accepted.
template <std::size_t MaxPayload>
class FrameDecoder
{
public:
  /// Free bytes after the buffered data; compacts the buffer first.
  ///
  /// @return the writable region; empty only when a single frame cannot fit.
  std::span<std::byte> space()
  {
    const std::span<std::byte> all{m_storage};
    if (m_consumed > 0)
    {
      std::copy(all.begin() + static_cast<std::ptrdiff_t>(m_consumed),
                all.begin() + static_cast<std::ptrdiff_t>(m_end), all.begin());
      m_end -= m_consumed;
      m_consumed = 0;
    }
    return all.subspan(m_end);
  }

  /// Marks bytes just written into `space()` as buffered data.
  ///
  /// @param[in] count bytes written; at most `space().size()`.
  void commit(std::size_t count) { m_end += count; }

  /// Extracts the next complete frame.
  ///
  /// @return the payload, valid until the next call to `space`, `next` or `reset`; none when
  ///         no complete frame is buffered; `BAD_LENGTH` or `TOO_LARGE` on a bad prefix.
  ///
  /// After an error the bad bytes stay buffered and `next` keeps returning the error; the
  /// caller must `reset` (the network loop closes the connection).
  [[nodiscard]] std::expected<std::optional<std::span<const std::byte>>, FrameError> next()
  {
    const std::span<const std::byte> pending{
        std::span<const std::byte>{m_storage}.subspan(m_consumed, m_end - m_consumed)};
    const auto prefix = parseLength(pending);
    if (!prefix)
    {
      return std::unexpected{prefix.error()};
    }
    if (!*prefix)
    {
      return std::nullopt;
    }
    if ((*prefix)->length > MaxPayload)
    {
      return std::unexpected{FrameError::TOO_LARGE};
    }
    const std::size_t length{static_cast<std::size_t>((*prefix)->length)};
    const std::size_t total{(*prefix)->prefixBytes + length};
    if (pending.size() < total)
    {
      return std::nullopt;
    }
    m_consumed += total;
    return pending.subspan((*prefix)->prefixBytes, length);
  }

  /// Discards all buffered data.
  void reset()
  {
    m_consumed = 0;
    m_end = 0;
  }

private:
  std::array<std::byte, MaxPayload + MAX_PREFIX_BYTES> m_storage{}; ///< Buffered stream bytes.
  std::size_t m_consumed{};                                         ///< Start of unread data.
  std::size_t m_end{};                                              ///< End of buffered data.
};

/// Decoder for inbound command requests.
using RequestDecoder = FrameDecoder<starfinder_Request_size>;

/// Largest outbound frame: a maximal response plus its length prefix.
inline constexpr std::size_t MAX_RESPONSE_FRAME{starfinder_Response_size + MAX_PREFIX_BYTES};

/// Decodes a request payload.
///
/// @param[in] payload one frame's payload.
/// @return the request; none if nanopb cannot decode it.
[[nodiscard]] std::optional<starfinder_Request> decodeRequest(std::span<const std::byte> payload);

/// Encodes a response with its length prefix.
///
/// @param[in] response the response.
/// @param[out] out buffer for the frame.
/// @return the written prefix and payload (a view of `out`); empty if encoding fails.
[[nodiscard]] std::span<const std::byte>
encodeResponse(const starfinder_Response& response, std::span<std::byte, MAX_RESPONSE_FRAME> out);

} // namespace core
