/// @file
/// Camera service: live view and full-resolution photos from one camera sensor.

#pragma once

#include "core/camera/live_view_chunker.hpp"
#include "core/hw/camera_sensor.hpp"
#include "core/reject_reason.hpp"
#include "proto/camera.pb.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>

namespace core
{

/// Longest wait for the ground station to open the capture connection, in µs. Also the
/// longest wait for the photo's size once the capture has started.
inline constexpr uint64_t CAPTURE_CONNECT_TIMEOUT_US{5'000'000};

/// Longest a photo's stream may make no progress (the ground station takes no bytes) before
/// the photo fails, in µs.
inline constexpr uint64_t CAPTURE_STALL_TIMEOUT_US{5'000'000};

/// Longest a live-view frame may take to report its size before it is abandoned, in µs, so
/// that a capture the sensor lost does not end live view for good.
inline constexpr uint64_t LIVE_VIEW_SIZE_TIMEOUT_US{2'000'000};

/// Default most frame bytes one `CameraService::step` reads from the sensor.
inline constexpr std::size_t CAMERA_STEP_BYTES{4096};

/// Live-view rates accepted by `CameraControl::liveView`, in frames per second.
inline constexpr float LIVE_VIEW_MIN_RATE_HZ{1.0F};
inline constexpr float LIVE_VIEW_MAX_RATE_HZ{10.0F};

/// What the camera is doing.
enum class CameraState : uint8_t
{
  IDLE,      ///< Nothing.
  LIVE_VIEW, ///< Sending preview frames at the live-view rate.
  CAPTURING, ///< Taking and sending one photo.
};

/// The service's state for telemetry.
struct CameraSnapshot_t
{
  CameraState state{CameraState::IDLE}; ///< What the camera is doing.
  uint32_t framesSent{};                ///< Live-view frames sent whole.
  uint32_t framesDropped{};             ///< Live-view periods skipped or frames abandoned.
  uint32_t photosFailed{};              ///< Photos that ended without being sent whole.
  CameraSettings_t settings{};          ///< Settings last applied to the sensor.
};

/// Where the camera service sends what it produces: the runtime's sockets.
class CameraLink
{
public:
  CameraLink() = default;
  CameraLink(const CameraLink&) = delete;
  CameraLink& operator=(const CameraLink&) = delete;
  CameraLink(CameraLink&&) = delete;
  CameraLink& operator=(CameraLink&&) = delete;

  /// Send one `LiveViewChunk` datagram to the ground station, best effort.
  ///
  /// @param[in] datagram the encoded datagram.
  virtual void sendLiveView(std::span<const uint8_t> datagram) = 0;

  /// Open the capture port for the photo `captureId` and accept one connection.
  ///
  /// @param[in] captureId the photo's ID.
  ///
  /// @return false if the port cannot be opened.
  [[nodiscard]] virtual bool captureListening(uint32_t captureId) = 0;

  /// Whether the ground station has connected to the capture port.
  [[nodiscard]] virtual bool captureConnected() = 0;

  /// Send the next bytes of the capture stream without waiting.
  ///
  /// @param[in] bytes the next bytes of the stream.
  ///
  /// @return how many of `bytes` were taken, from the start: fewer than all (0 included) when
  ///         the connection cannot take more now; none if the connection was lost.
  [[nodiscard]] virtual std::optional<std::size_t>
  sendCapture(std::span<const std::byte> bytes) = 0;

  /// Close the capture connection and stop listening.
  virtual void closeCapture() = 0;

  /// Refuse every waiting capture client. Called while no photo is in progress, so a client too
  /// late for its photo is not taken for the next one's.
  virtual void refuseCaptureClients() = 0;

protected:
  ~CameraLink() = default;
};

/// The camera commands, as the command dispatcher sees them. None performs sensor or link
/// I/O: each only records the request, which the next `CameraService::step` carries out.
class CameraControl
{
public:
  CameraControl() = default;
  CameraControl(const CameraControl&) = delete;
  CameraControl& operator=(const CameraControl&) = delete;
  CameraControl(CameraControl&&) = delete;
  CameraControl& operator=(CameraControl&&) = delete;

  /// Accept new exposure and gain, applied at the next step.
  ///
  /// @param[in] settings the requested settings.
  /// @param[out] applied the settings that will be applied: manual values clamped to the
  ///                     sensor's limits. Set only on acceptance.
  /// @param[out] limits the sensor's limits. Set only on acceptance.
  /// @return accepted; `WRONG_MODE` while updating; `CAMERA_BUSY` while capturing;
  ///         `OUT_OF_RANGE` for a gain that is not a number.
  [[nodiscard]] virtual RequestResult configure(const CameraSettings_t& settings,
                                                CameraSettings_t& applied,
                                                CameraLimits_t& limits) = 0;

  /// Turn live view on at `rateHz`, or off.
  ///
  /// @param[in] enabled whether to send live view.
  /// @param[in] rateHz frames per second, `LIVE_VIEW_MIN_RATE_HZ` to `LIVE_VIEW_MAX_RATE_HZ`;
  ///                   ignored when disabled.
  /// @return accepted; `WRONG_MODE` while updating; `OUT_OF_RANGE` for a rate outside the
  ///         accepted range. While capturing, sets the state to return to afterwards.
  [[nodiscard]] virtual RequestResult liveView(bool enabled, float rateHz) = 0;

  /// Take one full-resolution photo, sent over the capture channel.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  /// @return the photo's capture ID; `WRONG_MODE` while updating; `CAMERA_BUSY` while
  ///         capturing.
  [[nodiscard]] virtual std::expected<uint32_t, RejectReason> capture(uint64_t nowUs) = 0;

  /// Get the TCP port the capture channel listens on.
  [[nodiscard]] virtual uint16_t capturePort() const = 0;

protected:
  ~CameraControl() = default;
};

/// Live view and photos from one sensor, advanced in bounded steps.
///
/// @details
/// Pure state machine: `Idle`, `LiveView`, `Capturing`. The dispatcher calls the
/// `CameraControl` operations; the camera task calls `step`, which alone touches the sensor
/// and the link. The runtime serializes the two sides.
///
/// Live view starts a VGA capture each period, then reads the frame at most `stepBytes` per
/// step and sends each `LiveViewChunk` as soon as its bytes are read, so no frame is
/// buffered. A period that arrives while a frame is in progress is skipped and counted
/// dropped; a sensor failure abandons the rest of the frame (the ground station discards
/// the incomplete frame) and counts it dropped. So does a frame whose size is not known
/// within `LIVE_VIEW_SIZE_TIMEOUT_US`; the next period starts a new capture.
///
/// A photo waits for the ground station to connect, captures at UXGA, then streams the
/// `CaptureHeader` (length-delimited) and the JPEG, reading at most `stepBytes` per step, and
/// returns to the state it was taken from. The link never waits: bytes it does not take stay
/// buffered (one chunk at most) and are sent first at the next step, before reading more. A
/// stream that makes no progress for `CAPTURE_STALL_TIMEOUT_US`, and any other failure, closes
/// the connection and counts the photo failed.
class CameraService final : public CameraControl
{
public:
  /// Create an idle service with default (auto exposure) settings.
  ///
  /// @param[in] sensor the camera; must outlive the service. Its limits are read once.
  /// @param[in] stepBytes most frame bytes one step reads; at least 1.
  explicit CameraService(CameraSensor& sensor, std::size_t stepBytes = CAMERA_STEP_BYTES);

  [[nodiscard]] RequestResult configure(const CameraSettings_t& settings, CameraSettings_t& applied,
                                        CameraLimits_t& limits) override;
  [[nodiscard]] RequestResult liveView(bool enabled, float rateHz) override;
  [[nodiscard]] std::expected<uint32_t, RejectReason> capture(uint64_t nowUs) override;
  [[nodiscard]] uint16_t capturePort() const override;

  /// Set the port reported by `capturePort`.
  ///
  /// @param[in] port the TCP port photos are fetched from.
  void setCapturePort(uint16_t port);

  /// Advance by one bounded step: apply pending settings, then live view or the photo.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  /// @param[in] updating the supervisor is in Updating: live view stops and commands are
  ///                     refused until a step without it.
  /// @param[in] link where datagrams and the capture stream go.
  void step(uint64_t nowUs, bool updating, CameraLink& link);

  /// Get the service's state for telemetry.
  [[nodiscard]] CameraSnapshot_t snapshot() const;

private:
  /// Where the photo in progress is.
  enum class CapturePhase : uint8_t
  {
    ARM,          ///< The capture port must be opened.
    WAIT_CONNECT, ///< Waiting for the ground station to connect.
    WAIT_SIZE,    ///< The sensor is capturing; its size is not known yet.
    STREAM,       ///< Sending the photo's bytes.
  };

  /// Where the live-view frame in progress is.
  enum class FramePhase : uint8_t
  {
    NONE,      ///< No frame in progress.
    WAIT_SIZE, ///< The sensor is capturing; its size is not known yet.
    READ,      ///< Reading and sending chunks.
  };

  /// Apply pending settings to the sensor.
  void applyPendingSettings();

  /// Advance live view: start a frame each period, read and send the one in progress.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  /// @param[in] link where datagrams go.
  void stepLiveView(uint64_t nowUs, CameraLink& link);

  /// Read and send up to `m_stepBytes` of the live-view frame in progress.
  ///
  /// @param[in] link where datagrams go.
  void readLiveView(CameraLink& link);

  /// Abandon the live-view frame in progress, counting it dropped.
  void dropFrame();

  /// Advance the photo in progress.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  /// @param[in] link where the capture stream goes.
  void stepCapture(uint64_t nowUs, CameraLink& link);

  /// Queue the photo's header once its size is known.
  ///
  /// @param[in] sizeBytes the photo's size; 0 if the capture failed.
  /// @param[in] nowUs telescope clock, in µs.
  ///
  /// @return false if the photo failed.
  [[nodiscard]] bool startStream(std::size_t sizeBytes, uint64_t nowUs);

  /// Send the unsent bytes, then read and send up to `m_stepBytes` of the photo; finish it
  /// when complete, fail it when stalled.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  /// @param[in] link where the capture stream goes.
  void streamCapture(uint64_t nowUs, CameraLink& link);

  /// Offer the unsent bytes to the link.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  /// @param[in] link where the capture stream goes.
  ///
  /// @return false if the connection was lost.
  [[nodiscard]] bool flushUnsent(uint64_t nowUs, CameraLink& link);

  /// Get the live-view period, in µs.
  [[nodiscard]] uint64_t periodUs() const;

  /// End the photo, failed or not, and return to the state it was taken from.
  ///
  /// @param[in] failed the photo failed, and is counted as such.
  /// @param[in] link the link whose capture connection is closed.
  void endCapture(bool failed, CameraLink& link);

  CameraSensor& m_sensor;                         ///< The camera.
  std::size_t m_stepBytes;                        ///< Most frame bytes one step reads.
  CameraLimits_t m_limits;                        ///< The sensor's limits, read at construction.
  CameraState m_state{CameraState::IDLE};         ///< What the camera is doing.
  CameraState m_returnState{CameraState::IDLE};   ///< State to return to after the photo.
  bool m_updating{false};                         ///< The last step was in Updating.
  CameraSettings_t m_settings{};                  ///< Settings last applied to the sensor.
  std::optional<CameraSettings_t> m_pending;      ///< Settings to apply at the next step.
  uint16_t m_capturePort{};                       ///< Port reported by `capturePort`.
  float m_rateHz{5.0F};                           ///< Live-view rate.
  std::optional<uint64_t> m_nextFrameUs;          ///< Next live-view period; none: at once.
  FramePhase m_framePhase{FramePhase::NONE};      ///< Live-view frame in progress.
  uint64_t m_frameStartUs{};                      ///< When that frame's capture started.
  uint32_t m_nextFrameId{};                       ///< ID of the next live-view frame.
  LiveViewChunker m_chunker{0, 0};                ///< Chunks of the frame in progress.
  uint32_t m_chunkIndex{};                        ///< Chunk being filled.
  std::size_t m_chunkFill{};                      ///< Bytes of that chunk read so far.
  CapturePhase m_capturePhase{CapturePhase::ARM}; ///< Where the photo is.
  uint32_t m_captureId{};                         ///< ID of the latest photo.
  uint64_t m_phaseStartUs{};                      ///< When the current wait began.
  std::size_t m_captureRemaining{};               ///< Photo bytes not yet read.
  std::size_t m_unsentBegin{};                    ///< First byte of `m_buffer` not yet sent.
  std::size_t m_unsentEnd{};                      ///< End of the bytes of `m_buffer` to send.
  uint64_t m_lastProgressUs{};                    ///< When the link last took photo bytes.
  CameraSnapshot_t m_counters{};                  ///< Telemetry counters.
  std::array<std::byte, LiveViewChunker::CHUNK_BYTES> m_buffer{};  ///< Bytes read, unsent.
  std::array<uint8_t, starfinder_LiveViewChunk_size> m_datagram{}; ///< Encoded chunk.
};

} // namespace core
