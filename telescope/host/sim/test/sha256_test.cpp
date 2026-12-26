/// @file
/// Tests for sim::Sha256.

#include "sim/sha256.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>

namespace
{

/// @param[in] digest the digest.
///
/// @return the digest as lowercase hex.
std::string hex(const core::Sha256Digest& digest)
{
  static constexpr std::string_view DIGITS{"0123456789abcdef"};
  std::string text;
  for (const uint8_t byte : digest)
  {
    text += DIGITS[byte >> 4U];
    text += DIGITS[byte & 0xFU];
  }
  return text;
}

TEST(Sha256, KnownVectors)
{
  EXPECT_EQ(hex(sim::Sha256{}.digest()),
            "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");

  sim::Sha256 abc;
  const std::string_view text{"abc"};
  abc.update(std::as_bytes(std::span{text}));
  EXPECT_EQ(hex(abc.digest()), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");

  sim::Sha256 million;
  const std::array<std::byte, 4096> chunk{[]
                                          {
                                            std::array<std::byte, 4096> bytes{};
                                            bytes.fill(std::byte{'a'});
                                            return bytes;
                                          }()};
  std::size_t remaining{1'000'000};
  while (remaining > 0)
  {
    const std::size_t count{remaining < chunk.size() ? remaining : chunk.size()};
    million.update(std::span{chunk}.first(count));
    remaining -= count;
  }
  EXPECT_EQ(hex(million.digest()),
            "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
}

TEST(Sha256, MessagesThatSpillThePaddingIntoASecondBlock)
{
  // 56 bytes: the length no longer fits after the 0x80 byte in the first block.
  sim::Sha256 fiftySix;
  const std::string_view text{"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"};
  ASSERT_EQ(text.size(), 56U);
  fiftySix.update(std::as_bytes(std::span{text}));
  EXPECT_EQ(hex(fiftySix.digest()),
            "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");

  // 64 bytes: exactly one block, so the padding is a whole second block.
  sim::Sha256 sixtyFour;
  const std::array<std::byte, 64> block{[]
                                        {
                                          std::array<std::byte, 64> bytes{};
                                          bytes.fill(std::byte{'a'});
                                          return bytes;
                                        }()};
  sixtyFour.update(block);
  EXPECT_EQ(hex(sixtyFour.digest()),
            "ffe054fe7ae0cb6dc65c3af9b61d5209f439851db43d0ba5997337df154668eb");
}

TEST(Sha256, SplitUpdatesMatchOneUpdate)
{
  const std::string_view text{"The quick brown fox jumps over the lazy dog, again and again."};
  const auto bytes{std::as_bytes(std::span{text})};
  sim::Sha256 whole;
  whole.update(bytes);
  sim::Sha256 split;
  split.update(bytes.first(7));
  split.update(bytes.subspan(7, 50));
  split.update(bytes.subspan(57));
  EXPECT_EQ(whole.digest(), split.digest());
}

} // namespace
