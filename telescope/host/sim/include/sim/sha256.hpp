/// @file
/// SHA-256 (FIPS 180-4) for the simulator's firmware target.

#pragma once

#include "core/hw/firmware_update_target.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace sim
{

/// Incremental SHA-256 hasher.
class Sha256
{
public:
  /// Hash more bytes.
  ///
  /// @param[in] bytes the next bytes of the message.
  void update(std::span<const std::byte> bytes);

  /// Finish the message and get its digest. The hasher is spent afterwards.
  ///
  /// @return the SHA-256 of all bytes given to `update`.
  [[nodiscard]] core::Sha256Digest digest();

private:
  /// Mix one 64-byte block into the state.
  ///
  /// @param[in] block the block.
  void compress(std::span<const std::byte, 64> block);

  std::array<uint32_t, 8> m_state{0x6a09e667U, 0xbb67ae85U, 0x3c6ef372U, 0xa54ff53aU, 0x510e527fU,
                                  0x9b05688cU, 0x1f83d9abU, 0x5be0cd19U}; ///< Hash state.
  std::array<std::byte, 64> m_block{}; ///< Bytes of the block being filled.
  std::size_t m_blockLength{0};        ///< Bytes held in `m_block`.
  uint64_t m_totalBytes{0};            ///< Bytes hashed so far.
};

} // namespace sim
