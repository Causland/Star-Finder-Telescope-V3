/// @file
/// Thread-safe wrapper of the OTA session, shared by the control tick and the OTA task.

#pragma once

#include "core/hw/firmware_update_target.hpp"
#include "core/link_state.hpp"
#include "core/ota/ota_session.hpp"
#include "core/reject_reason.hpp"

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <span>

namespace runtime
{

/// Default TCP port of the OTA image channel.
inline constexpr uint16_t OTA_PORT{8004};

/// Serializes the control tick's and the OTA task's calls to one `core::OtaSession`.
///
/// @details
/// The OTA task's calls hold the session lock for their whole duration, flash operations
/// included. The tick therefore only tries the lock: when the OTA task holds it, `tick`
/// skips `step` (the next uncontended tick runs it; a skipped step only delays) and
/// returns at once. `start` only tries the lock too: when the OTA task holds it (a
/// deferred `abort` or `markValid` in `service`), the update is refused. `snapshot` reads a copy
/// kept under its own small lock, so telemetry never waits behind a flash operation either.
///
/// `tick` answers whether an update is in progress, from that copy when the session is held, so
/// the supervisor leaves Updating at the next tick after an update ended or could not start.
class OtaService final : public core::FirmwareUpdateGate
{
public:
  /// Create an idle service.
  ///
  /// @param[in] target the inactive slot; must outlive the service.
  explicit OtaService(core::FirmwareUpdateTarget& target);

  // Tick side.

  /// Accept or refuse an update; see `core::OtaSession::start`.
  ///
  /// @details
  /// Never waits for the OTA task: if it holds the session (a deferred `abort` or
  /// `markValid` writes flash), the update is refused with `OTA_FAILED`.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  /// @param[in] sizeBytes the image's size, in bytes.
  /// @param[in] sha256 the image's expected SHA-256.
  [[nodiscard]] core::RequestResult start(uint64_t nowUs, uint32_t sizeBytes,
                                          const core::Sha256Digest& sha256) override;

  /// Advance the session by one tick without waiting for the OTA task.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  /// @param[in] link the link state this tick.
  /// @return whether an update is in progress.
  [[nodiscard]] bool tick(uint64_t nowUs, core::LinkState link);

  /// Get the session's state for telemetry, from any thread, without waiting for the OTA
  /// task.
  ///
  /// @return the state as of the last call that changed it.
  [[nodiscard]] core::OtaSnapshot_t snapshot() const;

  // OTA task side.

  /// See `core::OtaSession::accepting`.
  [[nodiscard]] bool accepting() const;

  /// See `core::OtaSession::connected`.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  [[nodiscard]] bool connected(uint64_t nowUs);

  /// See `core::OtaSession::data`.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  /// @param[in] bytes the next bytes of the image.
  void data(uint64_t nowUs, std::span<const std::byte> bytes);

  /// See `core::OtaSession::service`.
  void service();

  /// See `core::OtaSession::rebootRequested`.
  [[nodiscard]] bool rebootRequested() const;

private:
  /// Copy the session's state for `snapshot`. Call with `m_mutex` held.
  void refresh();

  mutable std::mutex m_mutex; ///< Serializes calls to `m_session`.
  core::OtaSession m_session; ///< The update; guarded by `m_mutex`.

  mutable std::mutex m_snapshotMutex; ///< Guards `m_snapshot`.
  core::OtaSnapshot_t m_snapshot{};   ///< Copy of the session's state for `snapshot`.
};

} // namespace runtime
