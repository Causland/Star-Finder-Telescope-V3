#include "core/camera/live_view_chunker.hpp"

#include "proto/camera.pb.h"

#include <pb_encode.h>

#include <algorithm>
#include <cstring>

namespace core
{

static_assert(LiveViewChunker::CHUNK_BYTES == sizeof(starfinder_LiveViewChunk::data.bytes),
              "chunk size must match the proto bound in camera.options");

// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): a frame ID and a size, named so.
LiveViewChunker::LiveViewChunker(uint32_t frameId, std::size_t frameBytes)
    : m_frameId{frameId}, m_frameBytes{frameBytes}
{
}

std::size_t LiveViewChunker::chunkCount() const
{
  return (m_frameBytes + CHUNK_BYTES - 1) / CHUNK_BYTES;
}

std::size_t LiveViewChunker::chunkBytes(uint32_t index) const
{
  const std::size_t start = static_cast<std::size_t>(index) * CHUNK_BYTES;
  if (start >= m_frameBytes)
  {
    return 0;
  }
  return std::min(CHUNK_BYTES, m_frameBytes - start);
}

bool LiveViewChunker::encode(std::span<const std::byte> chunkData, uint32_t chunkIndex,
                             std::span<uint8_t> out, std::size_t& written) const
{
  if (chunkIndex >= chunkCount() || chunkData.size() != chunkBytes(chunkIndex))
  {
    return false;
  }

  starfinder_LiveViewChunk chunk = starfinder_LiveViewChunk_init_zero;
  chunk.frame_id = m_frameId;
  chunk.chunk_index = chunkIndex;
  chunk.chunk_count = static_cast<uint32_t>(chunkCount());
  chunk.data.size = static_cast<pb_size_t>(chunkData.size());
  std::memcpy(chunk.data.bytes, chunkData.data(), chunkData.size());

  pb_ostream_t stream = pb_ostream_from_buffer(out.data(), out.size());
  if (!pb_encode(&stream, starfinder_LiveViewChunk_fields, &chunk))
  {
    return false;
  }
  written = stream.bytes_written;
  return true;
}

} // namespace core
