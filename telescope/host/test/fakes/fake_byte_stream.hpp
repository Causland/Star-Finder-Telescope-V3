/// @file
/// Shared test fake for core::ByteStream.

#pragma once

#include "core/hw/byte_stream.hpp"

#include <algorithm>
#include <cstddef>
#include <limits>
#include <span>
#include <string>
#include <string_view>

namespace test
{

/// Serves the text a test pushed, in order, in chunks of a chosen size.
class FakeByteStream final : public core::ByteStream
{
public:
  /// Take the next pushed bytes, at most one chunk.
  ///
  /// @param[out] out the buffer to fill.
  ///
  /// @return the number of bytes copied.
  [[nodiscard]] std::size_t read(std::span<std::byte> out) override
  {
    const std::size_t count{std::min({out.size(), m_chunk, m_text.size()})};
    std::ranges::copy(std::as_bytes(std::span{m_text}).first(count), out.begin());
    m_text.erase(0, count);
    return count;
  }

  /// Add bytes after those still pending.
  ///
  /// @param[in] text the bytes.
  void push(std::string_view text) { m_text += text; }

  /// Limit how much one `read` returns; unlimited until called.
  ///
  /// @param[in] bytes the most bytes one `read` returns.
  void setChunk(std::size_t bytes) { m_chunk = bytes; }

  /// Count the bytes not read yet.
  ///
  /// @return the number of bytes.
  [[nodiscard]] std::size_t pending() const { return m_text.size(); }

private:
  std::string m_text;                                           ///< Bytes not read yet.
  std::size_t m_chunk{std::numeric_limits<std::size_t>::max()}; ///< Most bytes per `read`.
};

} // namespace test
