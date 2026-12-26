/// @file
/// Over-the-air update session: one image received, verified and activated.

#pragma once

#include "core/hw/firmware_update_target.hpp"
#include "core/link_state.hpp"
#include "core/reject_reason.hpp"

#include <cstddef>
#include <cstdint>
#include <span>

namespace core
{

/// Where an update is.
enum class OtaState : uint8_t
{
  IDLE,       ///< No update in progress.
  RECEIVING,  ///< An update was accepted; image bytes are expected.
  VERIFYING,  ///< The last byte arrived; the hash is being checked.
  ACTIVATING, ///< The hash matched; the image is being made the next boot's.
};

/// Whether an update is in progress in a state; the supervisor stays in Updating while one is.
///
/// @param[in] state the session's state.
/// @return false only when idle.
[[nodiscard]] constexpr bool isActive(OtaState state)
{
  return state != OtaState::IDLE;
}

/// Why the last update failed.
enum class OtaFailure : uint8_t
{
  NONE,     ///< No failure since the last accepted update.
  BEGIN,    ///< The update was refused, or the slot could not be opened.
  TOO_LONG, ///< More bytes arrived than the announced size.
  WRITE,    ///< Writing to the slot failed.
  FINISH,   ///< Closing or activating the slot failed.
  HASH,     ///< The image's SHA-256 differs from the announced one.
  TIMEOUT,  ///< No data arrived within `OTA_INACTIVITY_TIMEOUT_US`.
  LINK,     ///< The command link went silent or dropped, or the OTA stream was reopened.
};

/// Longest time without image data before an update fails, in µs.
inline constexpr uint64_t OTA_INACTIVITY_TIMEOUT_US{5'000'000};

/// The session's state for telemetry.
struct OtaSnapshot_t
{
  OtaState state{OtaState::IDLE};           ///< Where the update is.
  uint32_t bytesReceived{};                 ///< Image bytes written so far.
  bool confirmed{};                         ///< The running image is confirmed valid.
  bool bootedPendingVerify{};               ///< The running image was pending verification at boot.
  OtaFailure lastFailure{OtaFailure::NONE}; ///< Why the last update failed.
};

/// The part of the session the supervisor's `BeginUpdate` request uses.
class FirmwareUpdateGate
{
public:
  FirmwareUpdateGate() = default;
  FirmwareUpdateGate(const FirmwareUpdateGate&) = delete;
  FirmwareUpdateGate& operator=(const FirmwareUpdateGate&) = delete;
  FirmwareUpdateGate(FirmwareUpdateGate&&) = delete;
  FirmwareUpdateGate& operator=(FirmwareUpdateGate&&) = delete;

  /// Accept or refuse an update. Never calls the target.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  /// @param[in] sizeBytes announced image size.
  /// @param[in] sha256 announced image digest.
  /// @return accepted, or `OTA_FAILED` if an update cannot start.
  [[nodiscard]] virtual RequestResult start(uint64_t nowUs, uint32_t sizeBytes,
                                            const Sha256Digest& sha256) = 0;

protected:
  ~FirmwareUpdateGate() = default;
};

/// One firmware update, driven from two threads.
///
/// @details
/// The control tick calls `start` and `step`; they never call the target, so a slow flash
/// operation cannot hold up the tick. The OTA task calls `connected`, `data` and
/// `service`; only they call the target. The two sides share one session, so the runtime
/// must serialize calls to it. Cleanup the tick causes (`abort`, `markValid`) is deferred
/// to `service`.
///
/// An image is activated only after `finish` returned a digest equal to the announced one.
class OtaSession final : public FirmwareUpdateGate
{
public:
  /// Create an idle session.
  ///
  /// @param[in] target the inactive slot; must outlive the session. Its `pendingVerify`
  ///                   is read once: a running image that is not pending is confirmed.
  explicit OtaSession(FirmwareUpdateTarget& target);

  // Tick side.

  /// Accept or refuse an update; see `FirmwareUpdateGate::start`.
  ///
  /// @details
  /// Refused unless idle with no deferred abort pending and `0 < sizeBytes ≤ slot size`.
  /// A refusal while idle is recorded as the last failure (`BEGIN`).
  ///
  /// @param[in] nowUs telescope clock, in µs.
  /// @param[in] sizeBytes the image's size, in bytes.
  /// @param[in] sha256 the image's expected SHA-256.
  [[nodiscard]] RequestResult start(uint64_t nowUs, uint32_t sizeBytes,
                                    const Sha256Digest& sha256) override;

  /// Advance the session by one tick. Never calls the target.
  ///
  /// @details
  /// When the link becomes connected while the running image is unconfirmed, queues
  /// `markValid` for `service`; a failed `markValid` is retried on the next connect.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  /// @param[in] link the link state this tick.
  void step(uint64_t nowUs, LinkState link);

  // OTA task side.

  /// The ground station opened the OTA connection: open the slot.
  ///
  /// @details
  /// A second connection after the slot was opened (the first client hung up mid-image)
  /// fails the update with `LINK` instead of reopening the slot.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  /// @return true if the update can receive data.
  [[nodiscard]] bool connected(uint64_t nowUs);

  /// Write received image bytes; on the last byte, verify and activate the image.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  /// @param[in] bytes the next bytes of the image. Ignored unless `accepting`.
  void data(uint64_t nowUs, std::span<const std::byte> bytes);

  /// Run the cleanup the tick deferred: discard a failed image, confirm a good boot.
  void service();

  /// Whether image bytes are expected.
  [[nodiscard]] bool accepting() const;

  /// Whether a verified image was activated and the device should reboot.
  [[nodiscard]] bool rebootRequested() const;

  /// Get the session's state for telemetry.
  [[nodiscard]] OtaSnapshot_t snapshot() const;

private:
  /// End the update with a failure: back to idle, with `abort` deferred if the slot was opened.
  ///
  /// @param[in] failure why the update failed.
  void fail(OtaFailure failure);

  FirmwareUpdateTarget& m_target;             ///< The inactive slot.
  OtaState m_state{OtaState::IDLE};           ///< Where the update is.
  OtaFailure m_lastFailure{OtaFailure::NONE}; ///< Why the last update failed.
  uint32_t m_size{};                          ///< Announced image size.
  uint32_t m_received{};                      ///< Image bytes written so far.
  Sha256Digest m_sha256{};                    ///< Announced image digest.
  uint64_t m_lastDataUs{};                    ///< Time of the last data, or of the accept.
  bool m_opened{false};           ///< `begin` succeeded and the slot is not yet aborted.
  bool m_abortPending{false};     ///< `service` must abort the slot.
  bool m_markValidPending{false}; ///< `service` must confirm the running image.
  LinkState m_lastLink{LinkState::DISCONNECTED}; ///< The link state at the last `step`.
  bool m_bootedPendingVerify;                    ///< The target's `pendingVerify` at construction.
  bool m_confirmed;                              ///< The running image is confirmed valid.
  bool m_rebootRequested{false};                 ///< A verified image was activated.
};

} // namespace core
