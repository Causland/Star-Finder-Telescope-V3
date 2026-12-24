/// @file
/// The inactive OTA app partition as the core's firmware update target.

#pragma once

#include "core/hw/firmware_update_target.hpp"

#include <esp_ota_ops.h>
#include <esp_partition.h>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace esp32
{

/// `FirmwareUpdateTarget` over ESP-IDF's `esp_ota_ops`: the update slot is the OTA app
/// partition `esp_ota_get_next_update_partition` names, the one not running.
///
/// Every call but `slotSizeBytes` reads or writes flash, which stalls flash-resident code on
/// both cores for its duration; only the OTA task calls them. Needs a partition table with two
/// OTA app slots and an otadata partition (`CONFIG_PARTITION_TABLE_TWO_OTA_LARGE`).
class EspFirmwareTarget final : public core::FirmwareUpdateTarget
{
public:
  /// Find the update slot. A table without one is logged; the slot then reports a size of 0,
  /// so every update is refused.
  EspFirmwareTarget();

  /// @copydoc core::FirmwareUpdateTarget::slotSizeBytes
  [[nodiscard]] uint32_t slotSizeBytes() const override;

  /// Start an update with `OTA_WITH_SEQUENTIAL_WRITES`, so the slot is erased sector by sector
  /// as `write` reaches it rather than all at once here. Fails while the running image awaits
  /// `markValid`.
  ///
  /// @copydoc core::FirmwareUpdateTarget::begin
  [[nodiscard]] bool begin() override;

  /// @copydoc core::FirmwareUpdateTarget::write
  [[nodiscard]] bool write(std::span<const std::byte> bytes) override;

  /// End the update, which validates the app image, then hash the bytes written back from
  /// flash.
  ///
  /// @copydoc core::FirmwareUpdateTarget::finish
  [[nodiscard]] std::optional<core::Sha256Digest> finish() override;

  /// Point otadata at the slot; ESP-IDF validates the image again first.
  ///
  /// @copydoc core::FirmwareUpdateTarget::activate
  [[nodiscard]] bool activate() override;

  /// Release the update's handle; the bytes written stay in the slot, never booted.
  void abort() override;

  /// The running partition's otadata state is `ESP_OTA_IMG_PENDING_VERIFY`. Needs
  /// `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`; an image flashed over USB has no such state.
  ///
  /// @copydoc core::FirmwareUpdateTarget::pendingVerify
  [[nodiscard]] bool pendingVerify() const override;

  /// Cancel the rollback; a failure is logged.
  ///
  /// @copydoc core::FirmwareUpdateTarget::markValid
  [[nodiscard]] bool markValid() override;

private:
  const esp_partition_t* m_slot; ///< The update slot, or null if the table has none.
  esp_ota_handle_t m_handle{};   ///< The update's handle while `m_open`.
  bool m_open{false};            ///< `begin` succeeded and neither `finish` nor `abort` ran.
  uint32_t m_written{};          ///< Bytes written since `begin`.
};

} // namespace esp32
