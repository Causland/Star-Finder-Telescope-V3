/// @file
/// Why a core owner refused a request, shared by every owner that decides requests.

#pragma once

#include <cstdint>
#include <expected>

namespace core
{

/// Why an owner refused a request. Mirrors the wire `RejectReason` in
/// `proto/command.proto`; the command dispatcher maps one to the other.
enum class RejectReason : uint8_t
{
  // Safety supervisor
  WRONG_MODE,             ///< The request is not allowed in the current mode.
  TRAJECTORY_EMPTY,       ///< StartTrajectory with an empty buffer.
  ABORT_TRAJECTORY_FIRST, ///< EnterManual during a trajectory.
  STOP_MOTION_FIRST,      ///< BeginUpdate in Manual or Trajectory.
  CLEAR_FAULT_FIRST,      ///< BeginUpdate in Fault.
  NOT_IN_FAULT,           ///< ClearFault outside Fault.
  FAULT_ACTIVE,           ///< ClearFault while a fault condition is still active.
  AXES_MOVING,            ///< ConfigSave while an axis may be moving.

  // Trajectory executor
  POINT_IN_PAST, ///< A trajectory point has `t ≤ now`.
  OUT_OF_ORDER,  ///< Trajectory points within a batch are not strictly increasing in `t`.
  BUFFER_FULL,   ///< The trajectory buffer would exceed its capacity.
  ID_MISMATCH,   ///< The batch's trajectory id differs from the buffered one.

  // Control loop
  BUSY, ///< The intent queue is full.

  // OTA session
  OTA_FAILED, ///< The update cannot start: not idle, or the image size does not fit the slot.

  // Camera service
  CAMERA_BUSY,  ///< A photo is in progress.
  OUT_OF_RANGE, ///< A value is outside its accepted range.
};

/// The decision on one request: accepted (has a value) or refused with a reason.
using RequestResult = std::expected<void, RejectReason>;

} // namespace core
