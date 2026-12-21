/// @file
/// Shared test fake for core::SettingsStore.

#pragma once

#include "core/hw/settings_store.hpp"

#include <algorithm>
#include <cstddef>
#include <expected>
#include <optional>
#include <span>
#include <vector>

namespace test
{

/// Holds the blob in memory; saves can be made to fail.
class FakeSettingsStore final : public core::SettingsStore
{
public:
  /// Copy the stored blob, if one is stored and fits.
  ///
  /// @param[out] buffer where the blob is copied to.
  ///
  /// @return its size, or none.
  [[nodiscard]] std::optional<std::size_t> load(std::span<std::byte> buffer) override
  {
    if (!m_stored || m_stored->size() > buffer.size())
    {
      return std::nullopt;
    }
    std::ranges::copy(*m_stored, buffer.begin());
    return m_stored->size();
  }

  /// Store the blob and count the save, or fail if `failSaves(true)`.
  ///
  /// @param[in] blob the bytes to store.
  ///
  /// @return nothing, or `SAVE_ERROR` when failing.
  [[nodiscard]] std::expected<void, int> save(std::span<const std::byte> blob) override
  {
    if (m_failSaves)
    {
      return std::unexpected{SAVE_ERROR};
    }
    m_stored.emplace(blob.begin(), blob.end());
    ++m_saveCount;
    return {};
  }

  /// Replace the stored blob, as an earlier save would have left it.
  ///
  /// @param[in] bytes the blob.
  void setStored(std::span<const std::byte> bytes) { m_stored.emplace(bytes.begin(), bytes.end()); }

  /// Forget the stored blob.
  void clear() { m_stored.reset(); }

  /// Make every later save fail, or succeed again.
  ///
  /// @param[in] fail true to fail.
  void failSaves(bool fail) { m_failSaves = fail; }

  /// @return the stored blob, or none.
  [[nodiscard]] const std::optional<std::vector<std::byte>>& stored() const { return m_stored; }

  /// @return the number of successful saves.
  [[nodiscard]] int saveCount() const { return m_saveCount; }

  /// The error code a failing save returns.
  static constexpr int SAVE_ERROR{-1};

private:
  std::optional<std::vector<std::byte>> m_stored; ///< The blob, or none.
  bool m_failSaves{};                             ///< Saves fail while true.
  int m_saveCount{};                              ///< Successful saves.
};

} // namespace test
