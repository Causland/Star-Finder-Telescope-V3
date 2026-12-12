/// @file
/// Storage interface for the configuration blob.

#pragma once

#include <cstddef>
#include <expected>
#include <optional>
#include <span>

namespace core
{

/// Persistent storage for one opaque blob: the saved configuration.
///
/// Implementations are storage only (NVS on the ESP32, a file in simulation); what the blob
/// means is the config store's. Calls may block on flash, so they never run in the control
/// tick.
class SettingsStore
{
public:
  SettingsStore() = default;
  SettingsStore(const SettingsStore&) = delete;
  SettingsStore& operator=(const SettingsStore&) = delete;
  SettingsStore(SettingsStore&&) = delete;
  SettingsStore& operator=(SettingsStore&&) = delete;

  /// Read the stored blob.
  ///
  /// @param[out] buffer where the blob is read to.
  ///
  /// @return the bytes read into `buffer`, or none if nothing is stored, it does not fit, or
  ///         the read failed.
  [[nodiscard]] virtual std::optional<std::size_t> load(std::span<std::byte> buffer) = 0;

  /// Replace the stored blob atomically: afterwards the old or the new one is stored, never
  /// part of either.
  ///
  /// @param[in] blob the bytes to store.
  ///
  /// @return nothing, or a platform error code for the log.
  [[nodiscard]] virtual std::expected<void, int> save(std::span<const std::byte> blob) = 0;

protected:
  ~SettingsStore() = default;
};

} // namespace core
