/// @file
/// SHA-256 for the simulator's firmware target.

#include "sim/sha256.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>

namespace sim
{

namespace
{

/// The round constants.
constexpr std::array<uint32_t, 64> ROUND_CONSTANTS{
    0x428a2f98U, 0x71374491U, 0xb5c0fbcfU, 0xe9b5dba5U, 0x3956c25bU, 0x59f111f1U, 0x923f82a4U,
    0xab1c5ed5U, 0xd807aa98U, 0x12835b01U, 0x243185beU, 0x550c7dc3U, 0x72be5d74U, 0x80deb1feU,
    0x9bdc06a7U, 0xc19bf174U, 0xe49b69c1U, 0xefbe4786U, 0x0fc19dc6U, 0x240ca1ccU, 0x2de92c6fU,
    0x4a7484aaU, 0x5cb0a9dcU, 0x76f988daU, 0x983e5152U, 0xa831c66dU, 0xb00327c8U, 0xbf597fc7U,
    0xc6e00bf3U, 0xd5a79147U, 0x06ca6351U, 0x14292967U, 0x27b70a85U, 0x2e1b2138U, 0x4d2c6dfcU,
    0x53380d13U, 0x650a7354U, 0x766a0abbU, 0x81c2c92eU, 0x92722c85U, 0xa2bfe8a1U, 0xa81a664bU,
    0xc24b8b70U, 0xc76c51a3U, 0xd192e819U, 0xd6990624U, 0xf40e3585U, 0x106aa070U, 0x19a4c116U,
    0x1e376c08U, 0x2748774cU, 0x34b0bcb5U, 0x391c0cb3U, 0x4ed8aa4aU, 0x5b9cca4fU, 0x682e6ff3U,
    0x748f82eeU, 0x78a5636fU, 0x84c87814U, 0x8cc70208U, 0x90befffaU, 0xa4506cebU, 0xbef9a3f7U,
    0xc67178f2U};

} // namespace

void Sha256::update(std::span<const std::byte> bytes)
{
  m_totalBytes += bytes.size();
  while (!bytes.empty())
  {
    const std::size_t count{std::min(bytes.size(), m_block.size() - m_blockLength)};
    std::ranges::copy(bytes.first(count), std::span{m_block}.subspan(m_blockLength).begin());
    m_blockLength += count;
    bytes = bytes.subspan(count);
    if (m_blockLength == m_block.size())
    {
      compress(m_block);
      m_blockLength = 0;
    }
  }
}

core::Sha256Digest Sha256::digest()
{
  const uint64_t bitLength{m_totalBytes * 8U};
  std::array<std::byte, 72> padding{};
  padding.at(0) = std::byte{0x80};
  // Pad with zeros so the length lands in the last 8 bytes of a block.
  const std::size_t zeros{(m_blockLength < 56 ? 56 : 120) - m_blockLength};
  for (std::size_t i{0}; i < 8; ++i)
  {
    padding.at(zeros + i) = static_cast<std::byte>(bitLength >> (56U - 8U * i));
  }
  update(std::span{padding}.first(zeros + 8));

  core::Sha256Digest result{};
  for (std::size_t i{0}; i < m_state.size(); ++i)
  {
    for (std::size_t j{0}; j < 4; ++j)
    {
      result.at((4 * i) + j) = static_cast<uint8_t>(m_state.at(i) >> (24U - 8U * j));
    }
  }
  return result;
}

void Sha256::compress(std::span<const std::byte, 64> block)
{
  std::array<uint32_t, 64> w{};
  for (std::size_t i{0}; i < 16; ++i)
  {
    const auto word{block.subspan(4 * i, 4)};
    w.at(i) = (static_cast<uint32_t>(word[0]) << 24U) | (static_cast<uint32_t>(word[1]) << 16U) |
              (static_cast<uint32_t>(word[2]) << 8U) | static_cast<uint32_t>(word[3]);
  }
  for (std::size_t i{16}; i < 64; ++i)
  {
    const uint32_t w15{w.at(i - 15)};
    const uint32_t w2{w.at(i - 2)};
    const uint32_t s0{std::rotr(w15, 7) ^ std::rotr(w15, 18) ^ (w15 >> 3U)};
    const uint32_t s1{std::rotr(w2, 17) ^ std::rotr(w2, 19) ^ (w2 >> 10U)};
    w.at(i) = w.at(i - 16) + s0 + w.at(i - 7) + s1;
  }

  auto [a, b, c, d, e, f, g, h] = m_state;
  for (std::size_t i{0}; i < 64; ++i)
  {
    const uint32_t s1{std::rotr(e, 6) ^ std::rotr(e, 11) ^ std::rotr(e, 25)};
    const uint32_t choose{(e & f) ^ (~e & g)};
    const uint32_t t1{h + s1 + choose + ROUND_CONSTANTS.at(i) + w.at(i)};
    const uint32_t s0{std::rotr(a, 2) ^ std::rotr(a, 13) ^ std::rotr(a, 22)};
    const uint32_t majority{(a & b) ^ (a & c) ^ (b & c)};
    const uint32_t t2{s0 + majority};
    h = g;
    g = f;
    f = e;
    e = d + t1;
    d = c;
    c = b;
    b = a;
    a = t1 + t2;
  }
  m_state[0] += a;
  m_state[1] += b;
  m_state[2] += c;
  m_state[3] += d;
  m_state[4] += e;
  m_state[5] += f;
  m_state[6] += g;
  m_state[7] += h;
}

} // namespace sim
