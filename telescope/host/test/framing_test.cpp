/// @file
/// Framing: length-prefix parsing, frame splitting, and request/response coding.

#include "core/link/framing.hpp"

#include <gtest/gtest.h>
#include <pb_decode.h>
#include <pb_encode.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <optional>
#include <span>
#include <vector>

namespace
{

/// Views bytes as the unsigned chars nanopb expects.
///
/// @param[in] bytes the bytes.
/// @return the same memory as `pb_byte_t`.
const pb_byte_t* pbBytes(std::span<const std::byte> bytes)
{
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): std::byte and uint8_t alias.
  return reinterpret_cast<const pb_byte_t*>(bytes.data());
}

/// Views writable bytes as the unsigned chars nanopb expects.
///
/// @param[in] bytes the bytes.
/// @return the same memory as `pb_byte_t`.
pb_byte_t* pbBytesMut(std::span<std::byte> bytes)
{
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): std::byte and uint8_t alias.
  return reinterpret_cast<pb_byte_t*>(bytes.data());
}

/// Builds a length-delimited frame for a request with the given command tag.
///
/// @param[in] tag the request's `which_command`; Hello and Ping carry no data worth setting.
/// @return the frame bytes.
std::vector<std::byte> makeFrame(pb_size_t tag)
{
  starfinder_Request request = starfinder_Request_init_zero;
  request.which_command = tag;
  std::array<std::byte, 64> buffer{};
  pb_ostream_t stream = pb_ostream_from_buffer(pbBytesMut(buffer), buffer.size());
  EXPECT_TRUE(pb_encode_ex(&stream, &starfinder_Request_msg, &request, PB_ENCODE_DELIMITED));
  return {buffer.begin(),
          std::next(buffer.begin(), static_cast<std::ptrdiff_t>(stream.bytes_written))};
}

/// Copies bytes into the decoder's free space and commits them.
///
/// @param[in,out] decoder the decoder.
/// @param[in] bytes the bytes to push; must fit.
template <typename Decoder>
void push(Decoder& decoder, std::span<const std::byte> bytes)
{
  auto space = decoder.space();
  ASSERT_GE(space.size(), bytes.size());
  std::copy(bytes.begin(), bytes.end(), space.begin());
  decoder.commit(bytes.size());
}

/// Reads the next frame and decodes it as a request.
///
/// @param[in,out] decoder the decoder.
/// @return the request; zeroed, with a recorded failure, if no complete frame was buffered.
starfinder_Request nextRequest(core::RequestDecoder& decoder)
{
  const auto frame = decoder.next();
  if (frame.has_value() && frame.value().has_value())
  {
    if (const auto request = core::decodeRequest(frame.value().value()); request.has_value())
    {
      return request.value();
    }
  }
  ADD_FAILURE() << "no decodable frame buffered";
  return starfinder_Request_init_zero;
}

} // namespace

TEST(Framing, SingleFrameDecodes)
{
  core::RequestDecoder decoder;
  push(decoder, makeFrame(starfinder_Request_ping_tag));
  const auto request = nextRequest(decoder);
  EXPECT_EQ(request.which_command, starfinder_Request_ping_tag);
  const auto again = decoder.next();
  ASSERT_TRUE(again.has_value());
  EXPECT_FALSE(again.value().has_value());
}

TEST(Framing, TwoFramesInOneReadComeOutInOrder)
{
  core::RequestDecoder decoder;
  auto bytes = makeFrame(starfinder_Request_hello_tag);
  const auto ping = makeFrame(starfinder_Request_ping_tag);
  bytes.insert(bytes.end(), ping.begin(), ping.end());
  push(decoder, bytes);
  const auto hello = nextRequest(decoder);
  EXPECT_EQ(hello.which_command, starfinder_Request_hello_tag);
  const auto ping2 = nextRequest(decoder);
  EXPECT_EQ(ping2.which_command, starfinder_Request_ping_tag);
  const auto none = decoder.next();
  ASSERT_TRUE(none.has_value());
  EXPECT_FALSE(none.value().has_value());
}

TEST(Framing, FrameSplitByteByByteCompletesOnLastByte)
{
  core::RequestDecoder decoder;
  const auto frame = makeFrame(starfinder_Request_ping_tag);
  for (std::size_t i{}; i < frame.size(); ++i)
  {
    push(decoder, std::span{frame}.subspan(i, 1));
    const auto result = decoder.next();
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result.value().has_value(), i + 1 == frame.size());
  }
}

TEST(Framing, LengthOverMaxIsTooLarge)
{
  core::RequestDecoder decoder;
  std::array<std::byte, 16> buffer{};
  pb_ostream_t stream = pb_ostream_from_buffer(pbBytesMut(buffer), buffer.size());
  ASSERT_TRUE(pb_encode_varint(&stream, starfinder_Request_size + 1));
  push(decoder, std::span<const std::byte>{buffer}.first(stream.bytes_written));
  const auto result = decoder.next();
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error(), core::FrameError::TOO_LARGE);
}

TEST(Framing, UnterminatedVarintIsBadLength)
{
  core::RequestDecoder decoder;
  std::array<std::byte, core::MAX_PREFIX_BYTES> bytes{};
  bytes.fill(std::byte{0xFF});
  push(decoder, bytes);
  const auto result = decoder.next();
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error(), core::FrameError::BAD_LENGTH);
}

TEST(Framing, SpaceIsReclaimedAfterFramesAreRead)
{
  core::RequestDecoder decoder;
  const auto frame = makeFrame(starfinder_Request_ping_tag);
  for (int i{}; i < 100; ++i)
  {
    ASSERT_FALSE(decoder.space().empty());
    push(decoder, frame);
    const auto request = nextRequest(decoder);
    EXPECT_EQ(request.which_command, starfinder_Request_ping_tag);
  }
}

TEST(Framing, DecodeRequestRejectsGarbage)
{
  const std::array garbage{std::byte{0xFF}, std::byte{0xFF}, std::byte{0xFF}};
  EXPECT_FALSE(core::decodeRequest(garbage).has_value());
}

TEST(Framing, EncodedResponseDecodesBack)
{
  starfinder_Response response = starfinder_Response_init_zero;
  response.telescope_time_us = 1234;
  response.which_result = starfinder_Response_accepted_tag;
  std::array<std::byte, core::MAX_RESPONSE_FRAME> out{};
  const auto frame = core::encodeResponse(response, out);
  ASSERT_FALSE(frame.empty());

  core::FrameDecoder<starfinder_Response_size> decoder;
  push(decoder, frame);
  const auto payload = decoder.next();
  ASSERT_TRUE(payload.has_value());
  ASSERT_TRUE(payload.value().has_value());

  if (!payload.value().has_value())
  {
    FAIL() << "no frame"; // also lets clang-tidy see the optional is checked
  }
  const std::span<const std::byte> body{payload.value().value()};
  starfinder_Response decoded = starfinder_Response_init_zero;
  pb_istream_t stream = pb_istream_from_buffer(pbBytes(body), body.size());
  ASSERT_TRUE(pb_decode(&stream, &starfinder_Response_msg, &decoded));
  EXPECT_EQ(decoded.telescope_time_us, 1234U);
}

TEST(Framing, PartialFrameSurvivesCompaction)
{
  core::RequestDecoder decoder;
  const auto frame = makeFrame(starfinder_Request_ping_tag);
  const std::size_t half{frame.size() / 2};
  auto bytes = frame;
  bytes.insert(bytes.end(), frame.begin(),
               std::next(frame.begin(), static_cast<std::ptrdiff_t>(half)));
  push(decoder, bytes);
  EXPECT_EQ(nextRequest(decoder).which_command, starfinder_Request_ping_tag);
  push(decoder, std::span{frame}.subspan(half));
  EXPECT_EQ(nextRequest(decoder).which_command, starfinder_Request_ping_tag);
}

TEST(Framing, LengthOfExactlyMaxPayloadIsAccepted)
{
  core::FrameDecoder<8> decoder;
  std::array<std::byte, 9> bytes{};
  bytes[0] = std::byte{8};
  push(decoder, bytes);
  const auto result = decoder.next();
  ASSERT_TRUE(result.has_value());
  if (!result.value().has_value())
  {
    FAIL() << "no frame";
  }
  EXPECT_EQ(result.value().value().size(), 8U);
}
