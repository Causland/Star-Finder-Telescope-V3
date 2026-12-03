/// @file
/// The command dispatcher: shape validation, immediate answers, and intent translation.

#include "core/dispatch/command_dispatcher.hpp"

#include "core/reject_reason.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <optional>
#include <span>
#include <string_view>

namespace core
{
namespace
{
static_assert(std::size(starfinder_TrajectoryAppend{}.points) <= MAX_APPEND_POINTS,
              "every wire batch must fit in a TrajectoryAppendIntent_t");

/// Copy a string into a fixed buffer, truncating it to fit and always terminating it.
///
/// @param[out] dest the buffer; must not be empty.
/// @param[in] src the string.
void copyTruncated(std::span<char> dest, std::string_view src)
{
  const std::size_t length{std::min(src.size(), dest.size() - 1)};
  std::copy_n(src.begin(), length, dest.begin());
  dest[length] = '\0';
}

/// An empty response stamped with a time.
///
/// @param[in] nowUs the telescope time, in µs.
///
/// @return the response, with no result set.
starfinder_Response stamped(uint64_t nowUs)
{
  starfinder_Response response = starfinder_Response_init_zero;
  response.telescope_time_us = nowUs;
  return response;
}

/// An `Accepted` response.
///
/// @param[in] nowUs the telescope time, in µs.
///
/// @return the response.
starfinder_Response accepted(uint64_t nowUs)
{
  starfinder_Response response{stamped(nowUs)};
  response.which_result = starfinder_Response_accepted_tag;
  return response;
}

/// A `Rejected` response.
///
/// @param[in] nowUs the telescope time, in µs.
/// @param[in] reason the wire reason.
/// @param[in] detail the field or request name, or empty; truncated to fit.
///
/// @return the response.
starfinder_Response rejected(uint64_t nowUs, starfinder_RejectReason reason,
                             std::string_view detail = {})
{
  starfinder_Response response{stamped(nowUs)};
  response.which_result = starfinder_Response_rejected_tag;
  response.result.rejected.reason = reason;
  copyTruncated(response.result.rejected.detail, detail);
  return response;
}

/// An `invalid` rejection naming the field that failed shape validation.
///
/// @param[in] nowUs the telescope time, in µs.
/// @param[in] field the field name.
///
/// @return the response.
starfinder_Response invalid(uint64_t nowUs, std::string_view field)
{
  return rejected(nowUs, starfinder_RejectReason_REJECT_REASON_INVALID, field);
}

/// The proto field name of a request this firmware does not implement.
///
/// @param[in] whichCommand the request's `which_command`.
///
/// @return the name, or empty for a request this firmware implements.
std::string_view unsupportedName(pb_size_t whichCommand)
{
  switch (whichCommand)
  {
  case starfinder_Request_set_telemetry_rate_tag:
    return "set_telemetry_rate";
  case starfinder_Request_live_view_tag:
    return "live_view";
  case starfinder_Request_capture_tag:
    return "capture";
  case starfinder_Request_config_get_tag:
    return "config_get";
  case starfinder_Request_config_set_tag:
    return "config_set";
  case starfinder_Request_config_save_tag:
    return "config_save";
  case starfinder_Request_config_reset_tag:
    return "config_reset";
  case starfinder_Request_ota_begin_tag:
    return "ota_begin";
  default:
    return {};
  }
}

/// The wire reason with the same name as a core reason.
///
/// @param[in] reason the core reason.
///
/// @return the wire reason.
starfinder_RejectReason toWire(RejectReason reason)
{
  switch (reason)
  {
  case RejectReason::WRONG_MODE:
    return starfinder_RejectReason_REJECT_REASON_WRONG_MODE;
  case RejectReason::TRAJECTORY_EMPTY:
    return starfinder_RejectReason_REJECT_REASON_TRAJECTORY_EMPTY;
  case RejectReason::ABORT_TRAJECTORY_FIRST:
    return starfinder_RejectReason_REJECT_REASON_ABORT_TRAJECTORY_FIRST;
  case RejectReason::STOP_MOTION_FIRST:
    return starfinder_RejectReason_REJECT_REASON_STOP_MOTION_FIRST;
  case RejectReason::CLEAR_FAULT_FIRST:
    return starfinder_RejectReason_REJECT_REASON_CLEAR_FAULT_FIRST;
  case RejectReason::NOT_IN_FAULT:
    return starfinder_RejectReason_REJECT_REASON_NOT_IN_FAULT;
  case RejectReason::FAULT_ACTIVE:
    return starfinder_RejectReason_REJECT_REASON_FAULT_ACTIVE;
  case RejectReason::AXES_MOVING:
    return starfinder_RejectReason_REJECT_REASON_AXES_MOVING;
  case RejectReason::POINT_IN_PAST:
    return starfinder_RejectReason_REJECT_REASON_POINT_IN_PAST;
  case RejectReason::OUT_OF_ORDER:
    return starfinder_RejectReason_REJECT_REASON_OUT_OF_ORDER;
  case RejectReason::BUFFER_FULL:
    return starfinder_RejectReason_REJECT_REASON_BUFFER_FULL;
  case RejectReason::ID_MISMATCH:
    return starfinder_RejectReason_REJECT_REASON_ID_MISMATCH;
  }
  return starfinder_RejectReason_REJECT_REASON_UNSPECIFIED; // unreachable: every value handled
}

/// The first field of a `TrajectoryAppend` that fails shape validation.
///
/// @details
/// Time order, points in the past, capacity, and id are the executor's checks (state),
/// not shape. nanopb's decoder already bounds `points_count` to the array; it is checked
/// again so a struct filled any other way cannot read past it.
///
/// @param[in] append the request.
///
/// @return the field name, or none.
std::optional<std::string_view> invalidField(const starfinder_TrajectoryAppend& append)
{
  if (append.points_count == 0 || append.points_count > std::size(append.points))
  {
    return "points";
  }
  const std::span<const starfinder_TrajectoryPoint> points{append.points, append.points_count};
  if (!std::ranges::all_of(points, [](const auto& point) { return std::isfinite(point.az_deg); }))
  {
    return "points.az_deg";
  }
  if (!std::ranges::all_of(points, [](const auto& point) { return std::isfinite(point.el_deg); }))
  {
    return "points.el_deg";
  }
  return std::nullopt;
}

/// The first field of a `ManualMove` that fails shape validation.
///
/// @details
/// Rates and angles are not bounded here: the shaper caps rates, and the supervisor's
/// permits guard angles.
///
/// @param[in] move the request.
///
/// @return the field name, or none.
std::optional<std::string_view> invalidField(const starfinder_ManualMove& move)
{
  switch (move.which_move)
  {
  case starfinder_ManualMove_go_to_tag:
    if (!std::isfinite(move.move.go_to.az_deg))
    {
      return "go_to.az_deg";
    }
    if (!std::isfinite(move.move.go_to.el_deg))
    {
      return "go_to.el_deg";
    }
    return std::nullopt;
  case starfinder_ManualMove_rate_tag:
    if (!std::isfinite(move.move.rate.az_deg_s))
    {
      return "rate.az_deg_s";
    }
    if (!std::isfinite(move.move.rate.el_deg_s))
    {
      return "rate.el_deg_s";
    }
    return std::nullopt;
  case starfinder_ManualMove_stop_tag:
    return std::nullopt;
  default:
    return "move";
  }
}

/// The first field of a `Focus` that fails shape validation.
///
/// @param[in] focus the request.
///
/// @return the field name, or none.
std::optional<std::string_view> invalidField(const starfinder_Focus& focus)
{
  switch (focus.which_move)
  {
  case starfinder_Focus_go_to_deg_tag:
    return std::isfinite(focus.move.go_to_deg) ? std::nullopt
                                               : std::optional<std::string_view>{"go_to_deg"};
  case starfinder_Focus_jog_deg_tag:
    return std::isfinite(focus.move.jog_deg) ? std::nullopt
                                             : std::optional<std::string_view>{"jog_deg"};
  default:
    return "move";
  }
}

/// A `TrajectoryStart` has no fields, so nothing to validate.
///
/// @details
/// Each queued message has its own overload, with no catch-all, so a newly queued
/// message without a validator does not compile.
///
/// @return none.
std::optional<std::string_view> invalidField(const starfinder_TrajectoryStart& /*start*/)
{
  return std::nullopt;
}

/// @copydoc invalidField(const starfinder_TrajectoryStart&)
std::optional<std::string_view> invalidField(const starfinder_TrajectoryAbort& /*abort*/)
{
  return std::nullopt;
}

/// @copydoc invalidField(const starfinder_TrajectoryStart&)
std::optional<std::string_view> invalidField(const starfinder_ClearFault& /*clear*/)
{
  return std::nullopt;
}

/// The intent for a `TrajectoryAppend`; the request is valid.
///
/// @param[in] append the request.
///
/// @return the intent body.
IntentBody toIntent(const starfinder_TrajectoryAppend& append)
{
  TrajectoryAppendIntent_t intent{
      .id = append.trajectory_id, .points = {}, .count = append.points_count};
  std::ranges::transform(std::span{append.points}.first(intent.count), intent.points.begin(),
                         [](const starfinder_TrajectoryPoint& point)
                         {
                           return TrajectoryPoint_t{
                               .tUs = point.t_us, .azDeg = point.az_deg, .elDeg = point.el_deg};
                         });
  return intent;
}

/// @copydoc toIntent(const starfinder_TrajectoryAppend&)
IntentBody toIntent(const starfinder_TrajectoryStart& /*start*/)
{
  return StartTrajectoryIntent_t{};
}

/// @copydoc toIntent(const starfinder_TrajectoryAppend&)
IntentBody toIntent(const starfinder_TrajectoryAbort& /*abort*/)
{
  return AbortTrajectoryIntent_t{};
}

/// @copydoc toIntent(const starfinder_TrajectoryAppend&)
IntentBody toIntent(const starfinder_ClearFault& /*clear*/)
{
  return ClearFaultIntent_t{};
}

/// The intent for a `ManualMove`: stop ends Manual; go-to and rate start or replace a move.
///
/// @param[in] move the request; valid, so a variant is set.
///
/// @return the intent body.
IntentBody toIntent(const starfinder_ManualMove& move)
{
  switch (move.which_move)
  {
  case starfinder_ManualMove_go_to_tag:
    return ManualMoveIntent_t{
        .target = AzEl_t{.azDeg = move.move.go_to.az_deg, .elDeg = move.move.go_to.el_deg}};
  case starfinder_ManualMove_rate_tag:
    return ManualMoveIntent_t{
        .target = AzElRate_t{.azDps = move.move.rate.az_deg_s, .elDps = move.move.rate.el_deg_s}};
  default:
    return StopManualIntent_t{};
  }
}

/// @copydoc toIntent(const starfinder_TrajectoryAppend&)
IntentBody toIntent(const starfinder_Focus& focus)
{
  return focus.which_move == starfinder_Focus_go_to_deg_tag
             ? FocusIntent_t{.move = {.kind = FocusMoveKind::GO_TO, .deg = focus.move.go_to_deg}}
             : FocusIntent_t{.move = {.kind = FocusMoveKind::JOG, .deg = focus.move.jog_deg}};
}
} // namespace

/// @details
/// Shape errors are answered at once with `rejected{invalid: <field>}` and never queued.
template <typename Message>
DispatchOutcome CommandDispatcher::queue(uint64_t nowUs, const Message& message)
{
  if (const std::optional<std::string_view> field{invalidField(message)})
  {
    return counted(invalid(nowUs, *field));
  }
  const uint32_t tag{m_nextTag++};
  m_inFlightTag = tag;
  return Intent_t{.tag = tag, .body = toIntent(message)};
}

CommandDispatcher::CommandDispatcher(std::string_view firmwareVersion)
{
  copyTruncated(m_firmwareVersion, firmwareVersion);
}

DispatchOutcome CommandDispatcher::handle(uint64_t nowUs, const starfinder_Request& request)
{
  ++m_snapshot.requests;
  switch (request.which_command)
  {
  case 0:
    return counted(invalid(nowUs, "command"));
  case starfinder_Request_hello_tag:
  {
    starfinder_Response response{stamped(nowUs)};
    response.which_result = starfinder_Response_hello_tag;
    response.result.hello.protocol_version = starfinder_ProtocolVersion_PROTOCOL_VERSION_CURRENT;
    copyTruncated(response.result.hello.firmware_version, m_firmwareVersion.data());
    return response;
  }
  case starfinder_Request_ping_tag:
    return accepted(nowUs);
  case starfinder_Request_trajectory_append_tag:
    return queue(nowUs, request.command.trajectory_append);
  case starfinder_Request_trajectory_start_tag:
    return queue(nowUs, request.command.trajectory_start);
  case starfinder_Request_trajectory_abort_tag:
    return queue(nowUs, request.command.trajectory_abort);
  case starfinder_Request_manual_move_tag:
    return queue(nowUs, request.command.manual_move);
  case starfinder_Request_focus_tag:
    return queue(nowUs, request.command.focus);
  case starfinder_Request_clear_fault_tag:
    return queue(nowUs, request.command.clear_fault);
  default:
    return counted(rejected(nowUs, starfinder_RejectReason_REJECT_REASON_UNSUPPORTED,
                            unsupportedName(request.which_command)));
  }
}

/// @details
/// One request in flight: `handle` returning an intent puts its tag in flight, and only a
/// result with that tag completes it. A result with any other tag (stale, after `busy`, or
/// foreign) returns none and changes nothing, so it is never sent as a response. The
/// response carries the deciding tick's time, not the time `handle` was called.
std::optional<starfinder_Response> CommandDispatcher::complete(const IntentResult_t& result)
{
  if (m_inFlightTag != result.tag)
  {
    return std::nullopt;
  }
  m_inFlightTag.reset();
  return counted(result.result ? accepted(result.nowUs)
                               : rejected(result.nowUs, toWire(result.result.error())));
}

starfinder_Response CommandDispatcher::busy(uint64_t nowUs)
{
  m_inFlightTag.reset();
  return counted(rejected(nowUs, starfinder_RejectReason_REJECT_REASON_BUSY));
}

bool CommandDispatcher::inFlight() const
{
  return m_inFlightTag.has_value();
}

DispatcherSnapshot_t CommandDispatcher::snapshot() const
{
  return m_snapshot;
}

starfinder_Response CommandDispatcher::counted(const starfinder_Response& response)
{
  if (response.which_result == starfinder_Response_rejected_tag)
  {
    ++m_snapshot.rejected;
  }
  return response;
}

} // namespace core
