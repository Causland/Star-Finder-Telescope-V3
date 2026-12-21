/// @file
/// The simulator's settings store: the config blob in a host file, standing in for NVS.

#pragma once

#include "core/hw/settings_store.hpp"

#include <cstddef>
#include <expected>
#include <filesystem>
#include <optional>
#include <span>

namespace sim
{

/// Keeps the saved config blob in one file, so it survives a simulator restart (a simulated
/// reboot) and a scenario can supply one.
class FileSettingsStore final : public core::SettingsStore
{
public:
  /// Use a file; nothing is read or written until `load` or `save`.
  ///
  /// @param[in] path the blob's file. A missing file means nothing is stored.
  explicit FileSettingsStore(std::filesystem::path path);

  /// @copydoc core::SettingsStore::load
  [[nodiscard]] std::optional<std::size_t> load(std::span<std::byte> buffer) override;

  /// Replace the file's contents atomically, by writing a temporary file beside it and renaming
  /// it over the old one.
  ///
  /// @param[in] blob the bytes to store.
  ///
  /// @return nothing, or the `errno` of the failing call.
  [[nodiscard]] std::expected<void, int> save(std::span<const std::byte> blob) override;

private:
  std::filesystem::path m_path; ///< The blob's file.
};

} // namespace sim
