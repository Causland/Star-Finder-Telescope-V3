/// @file
/// Hardware interface for the inactive firmware slot an over-the-air update writes to.

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace core
{

/// A SHA-256 digest.
using Sha256Digest = std::array<uint8_t, 32>;

/// The inactive firmware slot, written during an update and activated once verified.
///
/// Implementations are drivers only: they perform flash operations, which may block, so
/// only the OTA task calls them, never the control tick. Whether an image is acceptable
/// (size, hash) is judged by the `OtaSession`.
class FirmwareUpdateTarget
{
public:
  FirmwareUpdateTarget() = default;
  FirmwareUpdateTarget(const FirmwareUpdateTarget&) = delete;
  FirmwareUpdateTarget& operator=(const FirmwareUpdateTarget&) = delete;
  FirmwareUpdateTarget(FirmwareUpdateTarget&&) = delete;
  FirmwareUpdateTarget& operator=(FirmwareUpdateTarget&&) = delete;

  /// Get the capacity of the inactive slot.
  ///
  /// @return the largest image the slot can hold, in bytes.
  [[nodiscard]] virtual uint32_t slotSizeBytes() const = 0;

  /// Open the inactive slot for writing.
  ///
  /// @return true if the slot is ready for `write`.
  [[nodiscard]] virtual bool begin() = 0;

  /// Append image bytes to the slot.
  ///
  /// @param[in] bytes the next bytes of the image.
  /// @return true if all bytes were written.
  [[nodiscard]] virtual bool write(std::span<const std::byte> bytes) = 0;

  /// Close the slot after the last byte.
  ///
  /// @return the SHA-256 of the bytes written, or `std::nullopt` if the slot could not be
  ///         closed or read back.
  [[nodiscard]] virtual std::optional<Sha256Digest> finish() = 0;

  /// Make the written image the one the next boot runs.
  ///
  /// @return true if the next boot will run the new image.
  [[nodiscard]] virtual bool activate() = 0;

  /// Discard a partly written image. Safe to call at any time after `begin`.
  virtual void abort() = 0;

  /// Whether the running image has not yet been confirmed after an update.
  ///
  /// @return true if the running image booted from an update and awaits `markValid`.
  [[nodiscard]] virtual bool pendingVerify() const = 0;

  /// Confirm the running image so it is not rolled back.
  ///
  /// @return true if the running image is confirmed.
  [[nodiscard]] virtual bool markValid() = 0;

protected:
  ~FirmwareUpdateTarget() = default;
};

} // namespace core
