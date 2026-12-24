/// @file
/// Telemetry: pacing, the mapping from snapshots to the wire message, and its encoding.

#include "core/telemetry/telemetry.hpp"

#include "core/axis_id.hpp"
#include "core/config/config_store.hpp"
#include "core/gps/gps.hpp"
#include "core/ota/ota_session.hpp"
#include "core/supervisor/safety_supervisor.hpp"
#include "core/text.hpp"
#include "core/vec3.hpp"

#include <pb_encode.h>

#include <cassert>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>
#include <string_view>

namespace core
{
namespace
{

/// The wire mode with the same name as a core mode.
///
/// @param[in] mode the core mode.
///
/// @return the wire mode.
starfinder_Mode toWire(Mode mode)
{
  switch (mode)
  {
  case Mode::HOLD:
    return starfinder_Mode_MODE_HOLD;
  case Mode::MANUAL:
    return starfinder_Mode_MODE_MANUAL;
  case Mode::TRAJECTORY:
    return starfinder_Mode_MODE_TRAJECTORY;
  case Mode::FAULT:
    return starfinder_Mode_MODE_FAULT;
  case Mode::UPDATING:
    return starfinder_Mode_MODE_UPDATING;
  }
  return starfinder_Mode_MODE_UNSPECIFIED; // unreachable: every value handled
}

/// The wire state with the same meaning as a camera state.
///
/// @param[in] state the camera state.
///
/// @return the wire state.
starfinder_CameraState_State toWire(CameraState state)
{
  switch (state)
  {
  case CameraState::IDLE:
    return starfinder_CameraState_State_STATE_IDLE;
  case CameraState::LIVE_VIEW:
    return starfinder_CameraState_State_STATE_LIVE_VIEW;
  case CameraState::CAPTURING:
    return starfinder_CameraState_State_STATE_CAPTURING;
  }
  return starfinder_CameraState_State_STATE_UNSPECIFIED;
}

/// The wire OTA failure with the same name as a core one.
///
/// @param[in] failure the core failure.
///
/// @return the wire failure.
starfinder_OtaFailure toWire(OtaFailure failure)
{
  switch (failure)
  {
  case OtaFailure::NONE:
    return starfinder_OtaFailure_OTA_FAILURE_NONE;
  case OtaFailure::BEGIN:
    return starfinder_OtaFailure_OTA_FAILURE_BEGIN;
  case OtaFailure::TOO_LONG:
    return starfinder_OtaFailure_OTA_FAILURE_TOO_LONG;
  case OtaFailure::WRITE:
    return starfinder_OtaFailure_OTA_FAILURE_WRITE;
  case OtaFailure::FINISH:
    return starfinder_OtaFailure_OTA_FAILURE_FINISH;
  case OtaFailure::HASH:
    return starfinder_OtaFailure_OTA_FAILURE_HASH;
  case OtaFailure::TIMEOUT:
    return starfinder_OtaFailure_OTA_FAILURE_TIMEOUT;
  case OtaFailure::LINK:
    return starfinder_OtaFailure_OTA_FAILURE_LINK;
  }
  return starfinder_OtaFailure_OTA_FAILURE_NONE; // unreachable: every value handled
}

/// The wire fault kind with the same name as a core one.
///
/// @param[in] kind the core kind.
///
/// @return the wire kind.
starfinder_FaultReason_Kind toWire(FaultKind kind)
{
  switch (kind)
  {
  case FaultKind::FEEDBACK_LOST:
    return starfinder_FaultReason_Kind_KIND_FEEDBACK_LOST;
  case FaultKind::IMU_IMPLAUSIBLE:
    return starfinder_FaultReason_Kind_KIND_IMU_IMPLAUSIBLE;
  case FaultKind::LIMIT_SWITCH_STUCK:
    return starfinder_FaultReason_Kind_KIND_LIMIT_SWITCH_STUCK;
  }
  return starfinder_FaultReason_Kind_KIND_UNSPECIFIED; // unreachable: every value handled
}

/// The wire axis with the same name as a core one.
///
/// @param[in] axis the core axis.
///
/// @return the wire axis.
starfinder_Axis toWire(AxisId axis)
{
  switch (axis)
  {
  case AxisId::AZ:
    return starfinder_Axis_AXIS_AZ;
  case AxisId::EL:
    return starfinder_Axis_AXIS_EL;
  case AxisId::FOCUS:
    return starfinder_Axis_AXIS_FOCUS;
  }
  return starfinder_Axis_AXIS_UNSPECIFIED; // unreachable: every value handled
}

/// A vector in the wire's precision.
///
/// @param[in] vec the vector.
///
/// @return the wire vector.
starfinder_Vec3 toWire(const Vec3_t& vec)
{
  return {.x = static_cast<float>(vec.x),
          .y = static_cast<float>(vec.y),
          .z = static_cast<float>(vec.z)};
}

/// One axis's state; an absent setpoint or output stays absent.
///
/// @param[in] axis the axis's snapshot.
///
/// @return the wire state.
starfinder_AxisState toWire(const AxisSnapshot_t& axis)
{
  return {.angle_deg = static_cast<float>(axis.angleDeg),
          .epoch = axis.epoch,
          .has_setpoint_deg = axis.setpointDeg.has_value(),
          .setpoint_deg = static_cast<float>(axis.setpointDeg.value_or(0.0)),
          .has_output_pulse_us = axis.outputUs.has_value(),
          .output_pulse_us = axis.outputUs.value_or(0),
          .feedback_ok = axis.feedbackOk,
          .limit_low = axis.limitLow,
          .limit_high = axis.limitHigh};
}

} // namespace

Telemetry::Telemetry(std::string_view firmwareVersion, float rateHz) : m_rateHz{rateHz}
{
  assert(rateHz >= MIN_TELEMETRY_RATE_HZ && rateHz <= MAX_TELEMETRY_RATE_HZ);
  copyTruncated(m_firmwareVersion, firmwareVersion);
}

/// @details
/// A call less than one period late keeps the schedule, so lateness does not add up. A later
/// one restarts the schedule from now, dropping the missed messages.
bool Telemetry::due(uint64_t nowUs)
{
  const auto periodUs{static_cast<uint64_t>(1'000'000.0F / m_rateHz)};
  if (m_lastUs && nowUs < *m_lastUs + periodUs)
  {
    return false;
  }
  const bool onSchedule{m_lastUs && nowUs < *m_lastUs + (2 * periodUs)};
  m_lastUs = onSchedule ? *m_lastUs + periodUs : nowUs;
  return true;
}

std::expected<void, std::string_view> Telemetry::setRate(float rateHz)
{
  // NaN fails every comparison, so it is out of range too.
  const bool inRange{rateHz >= MIN_TELEMETRY_RATE_HZ && rateHz <= MAX_TELEMETRY_RATE_HZ};
  if (!inRange)
  {
    return std::unexpected{"rate_hz"};
  }
  m_rateHz = rateHz;
  return {};
}

// cppcheck-suppress unusedFunction ; used by the host tests, so unused in the firmware build.
float Telemetry::rateHz() const
{
  return m_rateHz;
}

/// @details
/// The first connection is not a reconnect.
starfinder_Telemetry Telemetry::assemble(
    const ControlSnapshot_t& control, const LinkSnapshot_t& link, const ConfigSnapshot_t& config,
    // NOLINTNEXTLINE(bugprone-easily-swappable-parameters): two counts; the names say which.
    const std::optional<GpsFix_t>& gps, uint32_t freeHeapBytes, uint32_t logLinesDropped,
    const OtaSnapshot_t& ota, const CameraSnapshot_t& camera) const
{
  starfinder_Telemetry message = starfinder_Telemetry_init_zero;
  message.telescope_time_us = control.nowUs;

  message.mode = toWire(control.supervisor.mode);
  if (const auto& fault{control.supervisor.faultReason})
  {
    message.has_fault = true;
    message.fault.kind = toWire(fault->kind);
    message.fault.axis = fault->axis ? toWire(*fault->axis) : starfinder_Axis_AXIS_UNSPECIFIED;
  }
  message.horizon_limited = control.supervisor.horizonLimited;

  message.has_az = true;
  message.az = toWire(control.axes[AZ]);
  message.has_el = true;
  message.el = toWire(control.axes[EL]);
  message.has_focus = true;
  message.focus = toWire(control.axes[FOCUS]);

  message.has_trajectory = true;
  message.trajectory.trajectory_id = control.trajectory.id;
  message.trajectory.points_buffered = control.trajectory.buffered;
  message.trajectory.index = control.trajectory.index;
  message.trajectory.time_to_end_us = control.trajectory.timeToEndUs;

  if (gps)
  {
    message.has_gps = true;
    message.gps.lat_deg = gps->latDeg;
    message.gps.lon_deg = gps->lonDeg;
    message.gps.alt_m = static_cast<float>(gps->altM);
    message.gps.utc_unix_ms = gps->utcUnixMs;
    message.gps.age_us = gps->ageUs;
  }

  message.has_imu = true;
  if (control.imu.magUT)
  {
    message.imu.has_mag_ut = true;
    message.imu.mag_ut = toWire(*control.imu.magUT);
  }
  if (control.imu.accelG)
  {
    message.imu.has_accel_g = true;
    message.imu.accel_g = toWire(*control.imu.accelG);
  }
  message.imu.tube_elevation_deg = static_cast<float>(control.imu.tubeElevationDeg);
  message.imu.plausible = control.imu.plausible;

  message.has_system = true;
  copyTruncated(message.system.firmware_version, m_firmwareVersion.data());
  message.system.free_heap_bytes = freeHeapBytes;
  message.system.has_link = true;
  message.system.link.reconnects = link.connections > 0 ? link.connections - 1 : 0;
  message.system.link.bytes_in = link.bytesIn;
  message.system.link.bytes_out = link.bytesOut;
  message.system.link.udp_drops = link.udpDrops;
  message.system.log_lines_dropped = logLinesDropped;
  message.system.tick_overruns = control.overruns;
  message.system.ota_confirmed = ota.confirmed;
  message.system.booted_pending_verify = ota.bootedPendingVerify;
  message.system.last_ota_failure = toWire(ota.lastFailure);
  // Every fallback boots on the defaults; the boot log says why.
  message.system.config_source = config.source == ConfigSource::STORED
                                     ? starfinder_SystemState_ConfigSource_CONFIG_SOURCE_STORED
                                     : starfinder_SystemState_ConfigSource_CONFIG_SOURCE_DEFAULTS;
  message.system.config_unsaved = config.unsaved;

  message.has_camera = true;
  message.camera.state = toWire(camera.state);
  message.camera.frames_sent = camera.framesSent;
  message.camera.frames_dropped = camera.framesDropped;
  message.camera.photos_failed = camera.photosFailed;
  message.camera.auto_exposure = camera.settings.autoExposure;
  message.camera.exposure_us = camera.settings.exposureUs;
  message.camera.gain = camera.settings.gain;
  return message;
}

std::span<const std::byte> encodeTelemetry(const starfinder_Telemetry& message,
                                           std::span<std::byte, starfinder_Telemetry_size> out)
{
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): std::byte and uint8_t alias.
  auto* buffer{reinterpret_cast<pb_byte_t*>(out.data())};
  pb_ostream_t stream = pb_ostream_from_buffer(buffer, out.size());
  if (!pb_encode(&stream, &starfinder_Telemetry_msg, &message))
  {
    return {};
  }
  return out.first(stream.bytes_written);
}

} // namespace core
