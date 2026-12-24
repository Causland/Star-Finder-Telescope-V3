/// @file
/// The simulator's firmware update target: the inactive slot as a file in a host directory.

#pragma once

#include "core/hw/firmware_update_target.hpp"
#include "sim/sha256.hpp"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <optional>
#include <span>

namespace sim
{

/// The capacity of the simulated slot: a TWO_OTA_LARGE app slot, 1700 KiB.
inline constexpr uint32_t SIM_SLOT_SIZE_BYTES{0x1A9000};

/// Keeps the image in `slot.bin` and the awaiting-confirmation state in a `pending` marker file
/// under one directory, so both survive a simulator restart (a simulated reboot).
class FileFirmwareTarget final : public core::FirmwareUpdateTarget
{
public:
  /// Use a directory; it is created by `begin`.
  ///
  /// @param[in] dir the directory holding `slot.bin` and `pending`.
  /// @param[in] slotSizeBytes the capacity to report and enforce.
  FileFirmwareTarget(std::filesystem::path dir, uint32_t slotSizeBytes);

  /// @copydoc core::FirmwareUpdateTarget::slotSizeBytes
  [[nodiscard]] uint32_t slotSizeBytes() const override;

  /// Create the directory and truncate `slot.bin`.
  ///
  /// @copydoc core::FirmwareUpdateTarget::begin
  [[nodiscard]] bool begin() override;

  /// @copydoc core::FirmwareUpdateTarget::write
  [[nodiscard]] bool write(std::span<const std::byte> bytes) override;

  /// @copydoc core::FirmwareUpdateTarget::finish
  [[nodiscard]] std::optional<core::Sha256Digest> finish() override;

  /// Write the `pending` marker.
  ///
  /// @copydoc core::FirmwareUpdateTarget::activate
  [[nodiscard]] bool activate() override;

  /// Remove `slot.bin`.
  void abort() override;

  /// @copydoc core::FirmwareUpdateTarget::pendingVerify
  [[nodiscard]] bool pendingVerify() const override;

  /// Remove the `pending` marker.
  ///
  /// @return true if the marker is gone.
  [[nodiscard]] bool markValid() override;

private:
  std::filesystem::path m_dir; ///< The directory holding the slot and marker.
  uint32_t m_slotSizeBytes;    ///< The slot's capacity.
  bool m_pendingVerify;        ///< Whether the marker existed at construction.
  std::ofstream m_slot;        ///< The slot file while it is open for writing.
  uint64_t m_written{0};       ///< Bytes written since `begin`.
};

} // namespace sim
