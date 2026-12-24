/// @file
/// The command dispatcher: shape validation, immediate answers, and intent translation.

#include "core/dispatch/command_dispatcher.hpp"

#include "core/config/config.hpp"
#include "core/reject_reason.hpp"
#include "core/text.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <iterator>
#include <optional>
#include <span>
#include <string_view>
#include <tuple>

namespace core
{
namespace
{
static_assert(std::size(starfinder_TrajectoryAppend{}.points) <= MAX_APPEND_POINTS,
              "every wire batch must fit in a TrajectoryAppendIntent_t");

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
  case RejectReason::BUSY:
    return starfinder_RejectReason_REJECT_REASON_BUSY;
  case RejectReason::OTA_FAILED:
    return starfinder_RejectReason_REJECT_REASON_OTA_FAILED;
  case RejectReason::CAMERA_BUSY:
    return starfinder_RejectReason_REJECT_REASON_CAMERA_BUSY;
  case RejectReason::OUT_OF_RANGE:
    return starfinder_RejectReason_REJECT_REASON_OUT_OF_RANGE;
  }
  return starfinder_RejectReason_REJECT_REASON_UNSPECIFIED; // unreachable: every value handled
}

/// The intent for a request, or the name of its first field that fails shape validation.
using IntentOrField = std::expected<IntentBody, std::string_view>;

/// The intent for a `TrajectoryAppend`.
///
/// @details
/// Time order, points in the past, capacity, and id are the executor's checks (state),
/// not shape. nanopb's decoder already bounds `points_count` to the array; it is checked
/// again so a struct filled any other way cannot read past it.
///
/// @param[in] append the request.
///
/// @return the intent, or the invalid field.
IntentOrField toIntent(const starfinder_TrajectoryAppend& append)
{
  if (append.points_count == 0 || append.points_count > std::size(append.points))
  {
    return std::unexpected{"points"};
  }
  const std::span<const starfinder_TrajectoryPoint> points{append.points, append.points_count};
  if (!std::ranges::all_of(points, [](const auto& point) { return std::isfinite(point.az_deg); }))
  {
    return std::unexpected{"points.az_deg"};
  }
  if (!std::ranges::all_of(points, [](const auto& point) { return std::isfinite(point.el_deg); }))
  {
    return std::unexpected{"points.el_deg"};
  }

  TrajectoryAppendIntent_t intent{
      .id = append.trajectory_id, .points = {}, .count = append.points_count};
  std::ranges::transform(points, intent.points.begin(),
                         [](const starfinder_TrajectoryPoint& point)
                         {
                           return TrajectoryPoint_t{
                               .tUs = point.t_us, .azDeg = point.az_deg, .elDeg = point.el_deg};
                         });
  return intent;
}

/// The intent for a `ManualMove`: stop ends Manual; go-to and rate start or replace a move.
///
/// @details
/// Rates and angles are not bounded here: the shaper caps rates, and the supervisor's
/// permits guard angles.
///
/// @param[in] move the request.
///
/// @return the intent, or the invalid field.
IntentOrField toIntent(const starfinder_ManualMove& move)
{
  switch (move.which_move)
  {
  case starfinder_ManualMove_go_to_tag:
  {
    const starfinder_AzElAngle& goTo{move.move.go_to};
    if (!std::isfinite(goTo.az_deg))
    {
      return std::unexpected{"go_to.az_deg"};
    }
    if (!std::isfinite(goTo.el_deg))
    {
      return std::unexpected{"go_to.el_deg"};
    }
    return ManualMoveIntent_t{.target = AzEl_t{.azDeg = goTo.az_deg, .elDeg = goTo.el_deg}};
  }
  case starfinder_ManualMove_rate_tag:
  {
    const starfinder_AzElRate& rate{move.move.rate};
    if (!std::isfinite(rate.az_deg_s))
    {
      return std::unexpected{"rate.az_deg_s"};
    }
    if (!std::isfinite(rate.el_deg_s))
    {
      return std::unexpected{"rate.el_deg_s"};
    }
    return ManualMoveIntent_t{.target = AzElRate_t{.azDps = rate.az_deg_s, .elDps = rate.el_deg_s}};
  }
  case starfinder_ManualMove_stop_tag:
    return StopManualIntent_t{};
  default:
    return std::unexpected{"move"};
  }
}

/// The intent for a `Focus`.
///
/// @param[in] focus the request.
///
/// @return the intent, or the invalid field.
IntentOrField toIntent(const starfinder_Focus& focus)
{
  switch (focus.which_move)
  {
  case starfinder_Focus_go_to_deg_tag:
    if (!std::isfinite(focus.move.go_to_deg))
    {
      return std::unexpected{"go_to_deg"};
    }
    return FocusIntent_t{.move = {.kind = FocusMoveKind::GO_TO, .deg = focus.move.go_to_deg}};
  case starfinder_Focus_jog_deg_tag:
    if (!std::isfinite(focus.move.jog_deg))
    {
      return std::unexpected{"jog_deg"};
    }
    return FocusIntent_t{.move = {.kind = FocusMoveKind::JOG, .deg = focus.move.jog_deg}};
  default:
    return std::unexpected{"move"};
  }
}

/// The intent for a `TrajectoryStart`, which has no fields to validate.
///
/// @details
/// Each queued message has its own overload, with no catch-all, so a newly queued
/// message without one does not compile.
///
/// @return the intent.
IntentOrField toIntent(const starfinder_TrajectoryStart& /*start*/)
{
  return StartTrajectoryIntent_t{};
}

/// The intent for a `TrajectoryAbort`, which has no fields to validate.
///
/// @return the intent.
IntentOrField toIntent(const starfinder_TrajectoryAbort& /*abort*/)
{
  return AbortTrajectoryIntent_t{};
}

/// The intent for a `ClearFault`, which has no fields to validate.
///
/// @return the intent.
IntentOrField toIntent(const starfinder_ClearFault& /*clear*/)
{
  return ClearFaultIntent_t{};
}

/// The intent for an `OtaBegin`: the size must be positive.
///
/// @details
/// The slot's capacity is the session's check (state), not shape. The hash is fixed at 32
/// bytes by the wire type.
///
/// @param[in] begin the request.
///
/// @return the intent, or the invalid field.
IntentOrField toIntent(const starfinder_OtaBegin& begin)
{
  if (begin.size_bytes == 0)
  {
    return std::unexpected{"size_bytes"};
  }
  static_assert(sizeof(begin.sha256) == std::tuple_size_v<Sha256Digest>);
  BeginUpdateIntent_t intent{.sizeBytes = begin.size_bytes, .sha256 = {}};
  std::ranges::copy(begin.sha256, intent.sha256.begin());
  return intent;
}
} // namespace

/// @details
/// Only `OUT_OF_RANGE` names a field; the other reasons carry no detail.
starfinder_Response CommandDispatcher::cameraRefusal(uint64_t nowUs, RejectReason reason,
                                                     std::string_view field)
{
  return reject(nowUs, toWire(reason),
                reason == RejectReason::OUT_OF_RANGE ? field : std::string_view{});
}

/// @details
/// Shape errors are answered at once with `rejected{invalid: <field>}` and never queued.
template <typename Message>
DispatchOutcome CommandDispatcher::queue(uint64_t nowUs, const Message& message)
{
  const IntentOrField body{toIntent(message)};
  if (!body)
  {
    return reject(nowUs, starfinder_RejectReason_REJECT_REASON_INVALID, body.error());
  }
  return putInFlight(*body, InFlightKind::PLAIN);
}

Intent_t CommandDispatcher::putInFlight(const IntentBody& body, InFlightKind kind)
{
  const uint32_t tag{m_nextTag++};
  m_inFlight = InFlight_t{.tag = tag, .kind = kind};
  return Intent_t{.tag = tag, .body = body};
}

/// @details
/// The store validates the whole merged config, so the tick only ever receives a valid one.
/// The staged config is committed or discarded when the tick's result comes back.
DispatchOutcome CommandDispatcher::configSet(uint64_t nowUs, const starfinder_ConfigSet& set)
{
  if (!set.has_config)
  {
    return reject(nowUs, starfinder_RejectReason_REJECT_REASON_CONFIG_INVALID, "config");
  }
  const auto staged{m_config.stage(set.config)};
  if (!staged)
  {
    return reject(nowUs, starfinder_RejectReason_REJECT_REASON_CONFIG_INVALID,
                  staged.error().data());
  }
  return putInFlight(ApplyConfigIntent_t{.config = staged->control}, InFlightKind::APPLY_CONFIG);
}

CommandDispatcher::CommandDispatcher(std::string_view firmwareVersion, Telemetry& telemetry,
                                     ConfigStore& config, CameraControl* camera)
    : m_telemetry{telemetry}, m_config{config}, m_camera{camera}
{
  copyTruncated(m_firmwareVersion, firmwareVersion);
}

DispatchOutcome CommandDispatcher::handle(uint64_t nowUs, const starfinder_Request& request)
{
  ++m_snapshot.requests;
  const auto unsupported{
      [&](std::string_view name)
      { return reject(nowUs, starfinder_RejectReason_REJECT_REASON_UNSUPPORTED, name); }};
  switch (request.which_command)
  {
  case 0:
    return reject(nowUs, starfinder_RejectReason_REJECT_REASON_INVALID, "command");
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
  case starfinder_Request_set_telemetry_rate_tag:
  {
    const auto set{m_telemetry.setRate(request.command.set_telemetry_rate.rate_hz)};
    return set ? accepted(nowUs)
               : reject(nowUs, starfinder_RejectReason_REJECT_REASON_INVALID, set.error());
  }
  case starfinder_Request_live_view_tag:
  {
    if (m_camera == nullptr)
    {
      return unsupported("live_view");
    }
    const RequestResult result{
        m_camera->liveView(request.command.live_view.enabled, request.command.live_view.rate_hz)};
    return result ? accepted(nowUs) : cameraRefusal(nowUs, result.error(), "rate_hz");
  }
  case starfinder_Request_capture_tag:
  {
    if (m_camera == nullptr)
    {
      return unsupported("capture");
    }
    const std::expected<uint32_t, RejectReason> id{m_camera->capture(nowUs)};
    if (!id)
    {
      return cameraRefusal(nowUs, id.error(), {});
    }
    starfinder_Response response{stamped(nowUs)};
    response.which_result = starfinder_Response_capture_tag;
    response.result.capture.capture_id = *id;
    response.result.capture.port = m_camera->capturePort();
    return response;
  }
  case starfinder_Request_camera_config_tag:
  {
    if (m_camera == nullptr)
    {
      return unsupported("camera_config");
    }
    const starfinder_CameraConfig& wire{request.command.camera_config};
    CameraSettings_t applied;
    CameraLimits_t limits{};
    const RequestResult result{m_camera->configure(
        {.autoExposure = wire.auto_exposure, .exposureUs = wire.exposure_us, .gain = wire.gain},
        applied, limits)};
    if (!result)
    {
      return cameraRefusal(nowUs, result.error(), "gain");
    }
    starfinder_Response response{stamped(nowUs)};
    response.which_result = starfinder_Response_camera_config_tag;
    response.result.camera_config = {.auto_exposure = applied.autoExposure,
                                     .exposure_us = applied.exposureUs,
                                     .gain = applied.gain,
                                     .exposure_min_us = limits.exposureMinUs,
                                     .exposure_max_us = limits.exposureMaxUs,
                                     .gain_max = limits.gainMax};
    return response;
  }
  case starfinder_Request_config_get_tag:
  {
    starfinder_Response response{stamped(nowUs)};
    response.which_result = starfinder_Response_config_get_tag;
    response.result.config_get.has_config = true;
    response.result.config_get.config = toWire(m_config.current());
    return response;
  }
  case starfinder_Request_config_set_tag:
    return configSet(nowUs, request.command.config_set);
  case starfinder_Request_config_reset_tag:
    return putInFlight(ApplyConfigIntent_t{.config = m_config.stageDefaults().control},
                       InFlightKind::APPLY_CONFIG);
  case starfinder_Request_config_save_tag:
    return putInFlight(SaveConfigIntent_t{}, InFlightKind::SAVE_CONFIG);
  case starfinder_Request_ota_begin_tag:
  {
    const IntentOrField body{toIntent(request.command.ota_begin)};
    if (!body)
    {
      return reject(nowUs, starfinder_RejectReason_REJECT_REASON_INVALID, body.error());
    }
    return putInFlight(*body, InFlightKind::OTA_BEGIN);
  }
  default:
    return unsupported({});
  }
}

/// @details
/// One request in flight: `handle` returning an intent puts its tag in flight, and only a
/// result with that tag completes it. A result with any other tag (stale, after `busy`, or
/// foreign) returns none and changes nothing, so it is never sent as a response. The
/// response carries the deciding tick's time, not the time `handle` was called.
std::optional<starfinder_Response> CommandDispatcher::complete(const IntentResult_t& result)
{
  if (!m_inFlight || m_inFlight->tag != result.tag)
  {
    return std::nullopt;
  }
  const InFlightKind kind{m_inFlight->kind};
  m_inFlight.reset();
  if (kind == InFlightKind::OTA_BEGIN && result.result)
  {
    starfinder_Response response{stamped(result.nowUs)};
    response.which_result = starfinder_Response_ota_begin_tag;
    response.result.ota_begin.port = m_otaPort;
    return response;
  }
  if (kind == InFlightKind::APPLY_CONFIG || kind == InFlightKind::SAVE_CONFIG)
  {
    return completeConfig(kind, result);
  }
  return result.result ? accepted(result.nowUs)
                       : reject(result.nowUs, toWire(result.result.error()));
}

/// @details
/// The tick applied an accepted change, so it is committed even when nobody hears the
/// response (the connection dropped). The save runs here, after the supervisor's gate, and
/// not in the tick, so the flash write stays out of core's control step.
starfinder_Response CommandDispatcher::completeConfig(InFlightKind kind,
                                                      const IntentResult_t& result)
{
  if (!result.result)
  {
    if (kind == InFlightKind::APPLY_CONFIG)
    {
      m_config.discard();
    }
    return reject(result.nowUs, toWire(result.result.error()));
  }
  if (kind == InFlightKind::APPLY_CONFIG)
  {
    starfinder_Response response{stamped(result.nowUs)};
    response.which_result = starfinder_Response_config_set_tag;
    response.result.config_set.reboot_required = m_config.commit();
    return response;
  }
  if (!m_config.save())
  {
    return reject(result.nowUs, starfinder_RejectReason_REJECT_REASON_SAVE_FAILED);
  }
  return accepted(result.nowUs);
}

starfinder_Response CommandDispatcher::busy(uint64_t nowUs)
{
  if (m_inFlight && m_inFlight->kind == InFlightKind::APPLY_CONFIG)
  {
    m_config.discard();
  }
  m_inFlight.reset();
  return reject(nowUs, starfinder_RejectReason_REJECT_REASON_BUSY);
}

starfinder_Response CommandDispatcher::helloFirst(uint64_t nowUs)
{
  ++m_snapshot.requests;
  return reject(nowUs, starfinder_RejectReason_REJECT_REASON_HELLO_FIRST);
}

void CommandDispatcher::setOtaPort(uint16_t port)
{
  m_otaPort = port;
}

bool CommandDispatcher::inFlight() const
{
  return m_inFlight.has_value();
}

DispatcherSnapshot_t CommandDispatcher::snapshot() const
{
  return m_snapshot;
}

// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): time, enum, and text differ in type.
starfinder_Response CommandDispatcher::reject(uint64_t nowUs, starfinder_RejectReason reason,
                                              std::string_view detail)
{
  ++m_snapshot.rejected;
  starfinder_Response response{stamped(nowUs)};
  response.which_result = starfinder_Response_rejected_tag;
  response.result.rejected.reason = reason;
  copyTruncated(response.result.rejected.detail, detail);
  return response;
}

} // namespace core
