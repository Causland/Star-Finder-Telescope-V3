/// @file
/// LiveViewChunker splits one JPEG frame into datagram-sized chunks.

#include "core/camera/live_view_chunker.hpp"
#include "proto/camera.pb.h"

#include <gtest/gtest.h>
#include <pb_decode.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace
{

constexpr std::size_t CHUNK_BYTES = sizeof(starfinder_LiveViewChunk::data.bytes);
constexpr std::size_t MAX_UDP_PAYLOAD = 1472;

using Datagram = std::array<uint8_t, 2048>;

/// Encode `data` as chunk `index` of a frame; returns the encoded length (0 on failure).
///
/// @param[in] chunker the frame's chunker.
/// @param[in] data the chunk's bytes.
/// @param[in] index position of the chunk.
/// @param[out] out the buffer for the datagram.
// `encode` writes to `out` through a span, which cppcheck does not see.
// cppcheck-suppress-begin constParameterReference
std::size_t encodeChunk(const core::LiveViewChunker& chunker, std::span<const std::byte> data,
                        uint32_t index, Datagram& out)
{
  std::size_t written = 0;
  if (!chunker.encode(data, index, out, written))
  {
    return 0;
  }
  return written;
}
// cppcheck-suppress-end constParameterReference

} // namespace

TEST(LiveViewChunker, ChunkCountRoundsUp)
{
  EXPECT_EQ(core::LiveViewChunker(1, 1400).chunkCount(), 1U);
  EXPECT_EQ(core::LiveViewChunker(1, 1401).chunkCount(), 2U);
  EXPECT_EQ(core::LiveViewChunker(1, 0).chunkCount(), 0U);
}

TEST(LiveViewChunker, OneByteFrameIsOneChunk)
{
  EXPECT_EQ(core::LiveViewChunker(1, 1).chunkCount(), 1U);
}

TEST(LiveViewChunker, LastChunkCarriesRemainder)
{
  const core::LiveViewChunker chunker{1, 3000};
  ASSERT_EQ(chunker.chunkCount(), 3U);
  EXPECT_EQ(chunker.chunkBytes(0), 1400U);
  EXPECT_EQ(chunker.chunkBytes(1), 1400U);
  EXPECT_EQ(chunker.chunkBytes(2), 200U);
}

TEST(LiveViewChunker, EncodedChunkFitsOneDatagram)
{
  const core::LiveViewChunker chunker{4'000'000'000U, 3 * CHUNK_BYTES};
  const std::vector<std::byte> data(CHUNK_BYTES, std::byte{0xFF});
  Datagram out{};
  const std::size_t length = encodeChunk(chunker, data, 2, out);
  ASSERT_GT(length, 0U);
  EXPECT_LE(length, MAX_UDP_PAYLOAD);
}

TEST(LiveViewChunker, HeaderFieldsRoundTrip)
{
  const core::LiveViewChunker chunker{42, 3000};
  std::vector<std::byte> data(200);
  for (std::size_t i = 0; i < data.size(); ++i)
  {
    data[i] = static_cast<std::byte>(i);
  }
  Datagram out{};
  const std::size_t length = encodeChunk(chunker, data, 2, out);
  ASSERT_GT(length, 0U);

  starfinder_LiveViewChunk chunk = starfinder_LiveViewChunk_init_zero;
  pb_istream_t stream = pb_istream_from_buffer(out.data(), length);
  ASSERT_TRUE(pb_decode(&stream, starfinder_LiveViewChunk_fields, &chunk));
  EXPECT_EQ(chunk.frame_id, 42U);
  EXPECT_EQ(chunk.chunk_index, 2U);
  EXPECT_EQ(chunk.chunk_count, 3U);
  ASSERT_EQ(chunk.data.size, 200U);
  for (std::size_t i = 0; i < data.size(); ++i)
  {
    EXPECT_EQ(chunk.data.bytes[i], static_cast<uint8_t>(i));
  }
}

TEST(LiveViewChunker, RejectsBadIndexOrOversizedData)
{
  const core::LiveViewChunker chunker{1, 3000};
  const std::vector<std::byte> big(CHUNK_BYTES + 1);
  Datagram out{};
  EXPECT_EQ(encodeChunk(chunker, big, 0, out), 0U);
  EXPECT_EQ(encodeChunk(chunker, std::span<const std::byte>{big}.first(10), 3, out), 0U);
}

TEST(LiveViewChunker, RejectsDataNotTheChunksSize)
{
  const core::LiveViewChunker chunker{1, 3000};
  const std::vector<std::byte> data(CHUNK_BYTES);
  Datagram out{};
  EXPECT_EQ(encodeChunk(chunker, std::span<const std::byte>{data}.first(199), 2, out), 0U);
  EXPECT_EQ(encodeChunk(chunker, std::span<const std::byte>{data}.first(201), 2, out), 0U);
  EXPECT_EQ(encodeChunk(chunker, std::span<const std::byte>{data}.first(1399), 0, out), 0U);
  EXPECT_GT(encodeChunk(chunker, std::span<const std::byte>{data}.first(200), 2, out), 0U);
}
