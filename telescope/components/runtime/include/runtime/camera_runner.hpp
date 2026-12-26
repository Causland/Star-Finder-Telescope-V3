/// @file
/// Thread-safe wrapper of the camera service, shared by the command dispatcher and the camera
/// task.

#pragma once

#include "core/camera/camera_service.hpp"
#include "core/hw/camera_sensor.hpp"
#include "core/reject_reason.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <mutex>

namespace runtime
{

/// Serializes the dispatcher's and the camera task's calls to one `core::CameraService`.
///
/// @details
/// `step` holds the service lock for one bounded step, sensor and link I/O included; the link
/// never waits, so a step is bounded by its sensor reads. `configure`, `liveView` and `capture`
/// take the same lock; they do no I/O of their own (they only record the request), so they
/// wait at most for the step in progress. `capturePort` and `snapshot` read copies and never
/// wait behind a step.
class CameraRunner final : public core::CameraControl
{
public:
  /// Create an idle runner.
  ///
  /// @param[in] sensor the camera; must outlive the runner. Only `step` touches it after
  ///                   construction.
  /// @param[in] stepBytes most frame bytes one step reads; at least 1.
  explicit CameraRunner(core::CameraSensor& sensor,
                        std::size_t stepBytes = core::CAMERA_STEP_BYTES);

  // Dispatcher side.

  [[nodiscard]] core::RequestResult configure(const core::CameraSettings_t& settings,
                                              core::CameraSettings_t& applied,
                                              core::CameraLimits_t& limits) override;
  [[nodiscard]] core::RequestResult liveView(bool enabled, float rateHz) override;
  [[nodiscard]] std::expected<uint32_t, core::RejectReason> capture(uint64_t nowUs) override;
  [[nodiscard]] uint16_t capturePort() const override;

  /// See `core::CameraService::setCapturePort`.
  ///
  /// @param[in] port the TCP port photos are fetched from.
  void setCapturePort(uint16_t port);

  // Camera task side.

  /// Advance the service by one bounded step; see `core::CameraService::step`.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  /// @param[in] updating the supervisor is in Updating.
  /// @param[in] link where datagrams and the capture stream go.
  void step(uint64_t nowUs, bool updating, core::CameraLink& link);

  /// Get the service's state for telemetry, from any thread, without waiting for a step.
  ///
  /// @return the state as of the last call that changed it.
  [[nodiscard]] core::CameraSnapshot_t snapshot() const;

private:
  /// Copy the service's state for `snapshot`. Call with `m_mutex` held.
  void refresh();

  mutable std::mutex m_mutex;             ///< Serializes calls to `m_service`.
  core::CameraService m_service;          ///< The camera; guarded by `m_mutex`.
  std::atomic<uint16_t> m_capturePort{0}; ///< Copy of the service's capture port.

  mutable std::mutex m_snapshotMutex;  ///< Guards `m_snapshot`.
  core::CameraSnapshot_t m_snapshot{}; ///< Copy of the service's state for `snapshot`.
};

} // namespace runtime
