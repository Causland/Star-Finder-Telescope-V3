/// @file
/// Hardware interface for a serial byte source, such as the GPS receiver's UART.

#pragma once

#include <cstddef>
#include <span>

namespace core
{

/// Received bytes, in order.
///
/// Bytes can be lost (an overrun, a disconnected wire) without notice; the reader's protocol
/// has to detect that.
class ByteStream
{
public:
  ByteStream() = default;
  ByteStream(const ByteStream&) = delete;
  ByteStream& operator=(const ByteStream&) = delete;
  ByteStream(ByteStream&&) = delete;
  ByteStream& operator=(ByteStream&&) = delete;

  /// Take the bytes that have arrived, up to the size of the buffer. Must not block.
  ///
  /// @param[out] out the buffer to fill from its start.
  ///
  /// @return the number of bytes copied; 0 if there are none, or on a read error.
  [[nodiscard]] virtual std::size_t read(std::span<std::byte> out) = 0;

protected:
  ~ByteStream() = default;
};

} // namespace core
