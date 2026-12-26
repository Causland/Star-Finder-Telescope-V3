/// @file
/// Splits one live-view JPEG frame into datagram-sized chunks.

#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

namespace core
{

/// Pure description of how one frame divides into `LiveViewChunk` datagrams.
///
/// The caller supplies each chunk's bytes (read from the sensor in turn), so the frame is
/// never held whole. Every chunk but the last carries `CHUNK_BYTES`.
class LiveViewChunker
{
public:
  /// Payload bytes per chunk: the capacity of `LiveViewChunk.data`.
  static constexpr std::size_t CHUNK_BYTES = 1400;

  /// @param[in] frameId ID repeated in every chunk of this frame.
  /// @param[in] frameBytes total size of the frame.
  explicit LiveViewChunker(uint32_t frameId, std::size_t frameBytes);

  /// Get the number of chunks the frame needs: 0 for an empty frame.
  [[nodiscard]] std::size_t chunkCount() const;

  /// Get the payload size of chunk `index` (0 if out of range).
  ///
  /// @param[in] index position of the chunk.
  [[nodiscard]] std::size_t chunkBytes(uint32_t index) const;

  /// Encode one chunk as a `LiveViewChunk` datagram.
  ///
  /// @param[in] chunkData the chunk's bytes; exactly `chunkBytes(chunkIndex)` of them.
  /// @param[in] chunkIndex position of the chunk, below `chunkCount()`.
  /// @param[out] out buffer for the datagram.
  /// @param[out] written set to the datagram's length on success.
  ///
  /// @return false if the index or size is invalid or `out` is too small.
  [[nodiscard]] bool encode(std::span<const std::byte> chunkData, uint32_t chunkIndex,
                            std::span<uint8_t> out, std::size_t& written) const;

private:
  uint32_t m_frameId;
  std::size_t m_frameBytes;
};

} // namespace core
