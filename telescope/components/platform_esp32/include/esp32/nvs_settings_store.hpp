/// @file
/// NVS: starting the partition, and the config blob stored in it.

#pragma once

#include "core/hw/settings_store.hpp"

#include <cstddef>
#include <expected>
#include <optional>
#include <span>

namespace esp32
{

/// Start NVS, which holds the saved config and the Wi-Fi driver's calibration data. A partition
/// that is full or from a newer NVS format is erased and started again. Call once, first thing
/// in `app_main`; aborts on any other error.
void startNvs();

/// `SettingsStore` on one NVS blob: namespace "telescope", key "config". Needs `startNvs`.
///
/// Each call opens and closes the namespace. A save blocks flash-resident code on both cores
/// for its duration; it is logged with its size and time.
class NvsSettingsStore final : public core::SettingsStore
{
public:
  /// Read the blob.
  ///
  /// @param[out] buffer where the blob is read to.
  ///
  /// @return its size, or none if nothing is stored, it does not fit, or the read failed
  ///         (logged).
  [[nodiscard]] std::optional<std::size_t> load(std::span<std::byte> buffer) override;

  /// Write the blob and commit it. NVS writes the new entry before erasing the old one, so
  /// a power cut leaves one or the other.
  ///
  /// @param[in] blob the bytes to store.
  ///
  /// @return nothing, or the `esp_err_t` (logged).
  [[nodiscard]] std::expected<void, int> save(std::span<const std::byte> blob) override;
};

} // namespace esp32
