/// @file
/// Telemetry: each snapshot field lands in its own wire field, and the message encodes.

#include "core/axis_id.hpp"
#include "core/config/config_store.hpp"
#include "core/control/control_loop.hpp"
#include "core/gps/gps.hpp"
#include "core/link/link_snapshot.hpp"
#include "core/ota/ota_session.hpp"
#include "core/supervisor/safety_supervisor.hpp"
#include "core/telemetry/telemetry.hpp"
#include "core/vec3.hpp"
#include "proto/telemetry.pb.h"

#include <gtest/gtest.h>
#include <pb_decode.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>

namespace
{

/// A telemetry builder and the snapshots it reads, all at their defaults.
class TelemetryTest : public ::testing::Test
{
protected:
  /// The message for the current snapshots.
  ///
  /// @return the message.
  [[nodiscard]] starfinder_Telemetry assemble() const
  {
    return m_telemetry.assemble(m_control, m_link, m_config, m_gps, m_freeHeapBytes,
                                m_logLinesDropped, m_ota, m_camera);
  }

  core::Telemetry m_telemetry{"v1", 10.0F}; ///< Under test.
  // cppcheck-suppress unusedStructMember ; false positive: `assemble` reads it.
  core::CameraSnapshot_t m_camera;   ///< The camera service's snapshot.
  core::ControlSnapshot_t m_control; ///< The control loop's snapshot.
  // cppcheck-suppress unusedStructMember ; false positive: `assemble` reads it.
  core::LinkSnapshot_t m_link; ///< The link's snapshot.
  // cppcheck-suppress unusedStructMember ; false positive: `assemble` reads it.
  core::ConfigSnapshot_t m_config;     ///< The config store's snapshot.
  std::optional<core::GpsFix_t> m_gps; ///< The GPS fix.
  // cppcheck-suppress unusedStructMember ; false positive: `assemble` reads it.
  uint32_t m_freeHeapBytes{}; ///< Free heap, in bytes.
  // cppcheck-suppress unusedStructMember ; false positive: `assemble` reads it.
  uint32_t m_logLinesDropped{}; ///< Lines the log forwarder lost.
  // cppcheck-suppress unusedStructMember ; false positive: `assemble` reads it.
  core::OtaSnapshot_t m_ota; ///< The OTA session's snapshot.
};

/// Expects every field of a wire axis to match a snapshot that has a setpoint and an output.
///
/// @param[in] wire the wire axis.
/// @param[in] axis the snapshot.
void expectAxis(const starfinder_AxisState& wire, const core::AxisSnapshot_t& axis)
{
  EXPECT_FLOAT_EQ(wire.angle_deg, static_cast<float>(axis.angleDeg));
  EXPECT_EQ(wire.epoch, axis.epoch);
  EXPECT_TRUE(wire.has_setpoint_deg);
  EXPECT_FLOAT_EQ(wire.setpoint_deg, static_cast<float>(axis.setpointDeg.value_or(-1.0)));
  EXPECT_TRUE(wire.has_output_pulse_us);
  EXPECT_EQ(wire.output_pulse_us, axis.outputUs.value_or(0));
  EXPECT_EQ(wire.feedback_ok, axis.feedbackOk);
  EXPECT_EQ(wire.limit_low, axis.limitLow);
  EXPECT_EQ(wire.limit_high, axis.limitHigh);
}

TEST_F(TelemetryTest, OtaFieldsFromSnapshot)
{
  m_ota = {.confirmed = false, .lastFailure = core::OtaFailure::HASH};
  const starfinder_Telemetry message{assemble()};
  EXPECT_FALSE(message.system.ota_confirmed);
  EXPECT_EQ(message.system.last_ota_failure, starfinder_OtaFailure_OTA_FAILURE_HASH);
  EXPECT_FALSE(message.system.booted_pending_verify);

  m_ota = {.confirmed = true, .bootedPendingVerify = true};
  const starfinder_Telemetry booted{assemble()};
  EXPECT_TRUE(booted.system.ota_confirmed);
  EXPECT_TRUE(booted.system.booted_pending_verify);
}

TEST_F(TelemetryTest, StampsTheTicksTime)
{
  m_control.nowUs = 5'000'000;

  EXPECT_EQ(assemble().telescope_time_us, 5'000'000U);
}

TEST_F(TelemetryTest, MapsEveryMode)
{
  const std::array<std::pair<core::Mode, starfinder_Mode>, 5> cases{{
      {core::Mode::HOLD, starfinder_Mode_MODE_HOLD},
      {core::Mode::MANUAL, starfinder_Mode_MODE_MANUAL},
      {core::Mode::TRAJECTORY, starfinder_Mode_MODE_TRAJECTORY},
      {core::Mode::FAULT, starfinder_Mode_MODE_FAULT},
      {core::Mode::UPDATING, starfinder_Mode_MODE_UPDATING},
  }};
  for (const auto& [mode, wire] : cases)
  {
    m_control.supervisor.mode = mode;
    EXPECT_EQ(assemble().mode, wire);
  }
}

TEST_F(TelemetryTest, FaultIsAbsentWithoutACause)
{
  EXPECT_FALSE(assemble().has_fault);
}

TEST_F(TelemetryTest, MapsFaultKindAndAxis)
{
  struct Case_t
  {
    core::FaultReason_t reason;             ///< The snapshot's cause.
    starfinder_FaultReason_Kind wireKind{}; ///< Its kind on the wire.
    starfinder_Axis wireAxis{};             ///< Its axis on the wire.
  };
  const std::array<Case_t, 3> cases{{
      {.reason = {.kind = core::FaultKind::FEEDBACK_LOST, .axis = core::AxisId::EL},
       .wireKind = starfinder_FaultReason_Kind_KIND_FEEDBACK_LOST,
       .wireAxis = starfinder_Axis_AXIS_EL},
      {.reason = {.kind = core::FaultKind::IMU_IMPLAUSIBLE, .axis = {}},
       .wireKind = starfinder_FaultReason_Kind_KIND_IMU_IMPLAUSIBLE,
       .wireAxis = starfinder_Axis_AXIS_UNSPECIFIED},
      {.reason = {.kind = core::FaultKind::LIMIT_SWITCH_STUCK, .axis = core::AxisId::FOCUS},
       .wireKind = starfinder_FaultReason_Kind_KIND_LIMIT_SWITCH_STUCK,
       .wireAxis = starfinder_Axis_AXIS_FOCUS},
  }};
  for (const Case_t& fault : cases)
  {
    m_control.supervisor.faultReason = fault.reason;
    const starfinder_Telemetry message{assemble()};
    EXPECT_TRUE(message.has_fault);
    EXPECT_EQ(message.fault.kind, fault.wireKind);
    EXPECT_EQ(message.fault.axis, fault.wireAxis);
  }
}

TEST_F(TelemetryTest, MapsHorizonLimited)
{
  m_control.supervisor.horizonLimited = true;

  EXPECT_TRUE(assemble().horizon_limited);
}

TEST_F(TelemetryTest, MapsEachAxisToItsOwnField)
{
  m_control.axes[core::AZ] = {.angleDeg = 10.5,
                              .epoch = 1,
                              .setpointDeg = 11.5,
                              .outputUs = 1510,
                              .feedbackOk = true,
                              .limitLow = false,
                              .limitHigh = false};
  m_control.axes[core::EL] = {.angleDeg = 20.5,
                              .epoch = 2,
                              .setpointDeg = 21.5,
                              .outputUs = 1520,
                              .feedbackOk = false,
                              .limitLow = true,
                              .limitHigh = false};
  m_control.axes[core::FOCUS] = {.angleDeg = -30.5,
                                 .epoch = 3,
                                 .setpointDeg = -31.5,
                                 .outputUs = 1530,
                                 .feedbackOk = true,
                                 .limitLow = false,
                                 .limitHigh = true};

  const starfinder_Telemetry message{assemble()};

  EXPECT_TRUE(message.has_az);
  EXPECT_TRUE(message.has_el);
  EXPECT_TRUE(message.has_focus);
  expectAxis(message.az, m_control.axes[core::AZ]);
  expectAxis(message.el, m_control.axes[core::EL]);
  expectAxis(message.focus, m_control.axes[core::FOCUS]);
}

TEST_F(TelemetryTest, AbsentSetpointAndOutputStayAbsent)
{
  const starfinder_Telemetry message{assemble()};

  EXPECT_FALSE(message.az.has_setpoint_deg);
  EXPECT_FALSE(message.az.has_output_pulse_us);
}

TEST_F(TelemetryTest, MapsTrajectory)
{
  m_control.trajectory = {.id = 7, .buffered = 12, .index = 3, .timeToEndUs = -250};

  const starfinder_Telemetry message{assemble()};

  EXPECT_TRUE(message.has_trajectory);
  EXPECT_EQ(message.trajectory.trajectory_id, 7U);
  EXPECT_EQ(message.trajectory.points_buffered, 12U);
  EXPECT_EQ(message.trajectory.index, 3U);
  EXPECT_EQ(message.trajectory.time_to_end_us, -250);
}

TEST_F(TelemetryTest, MapsImu)
{
  m_control.imu = {.accelG = core::Vec3_t{.x = 0.1, .y = 0.2, .z = 0.9},
                   .magUT = core::Vec3_t{.x = 20.0, .y = -5.0, .z = 40.0},
                   .tubeElevationDeg = 45.0,
                   .plausible = true};

  const starfinder_Telemetry message{assemble()};

  EXPECT_TRUE(message.has_imu);
  EXPECT_TRUE(message.imu.has_accel_g);
  EXPECT_FLOAT_EQ(message.imu.accel_g.x, 0.1F);
  EXPECT_FLOAT_EQ(message.imu.accel_g.y, 0.2F);
  EXPECT_FLOAT_EQ(message.imu.accel_g.z, 0.9F);
  EXPECT_TRUE(message.imu.has_mag_ut);
  EXPECT_FLOAT_EQ(message.imu.mag_ut.x, 20.0F);
  EXPECT_FLOAT_EQ(message.imu.mag_ut.y, -5.0F);
  EXPECT_FLOAT_EQ(message.imu.mag_ut.z, 40.0F);
  EXPECT_FLOAT_EQ(message.imu.tube_elevation_deg, 45.0F);
  EXPECT_TRUE(message.imu.plausible);
}

TEST_F(TelemetryTest, MissingImuVectorsStayAbsent)
{
  const starfinder_Telemetry message{assemble()};

  EXPECT_TRUE(message.has_imu);
  EXPECT_FALSE(message.imu.has_mag_ut);
  EXPECT_FALSE(message.imu.has_accel_g);
}

TEST_F(TelemetryTest, MapsSystem)
{
  m_link.connections = 3;
  m_link.bytesIn = 10;
  m_link.bytesOut = 20;
  m_link.udpDrops = 4;
  m_freeHeapBytes = 1234;
  m_control.overruns = 5;

  const starfinder_Telemetry message{assemble()};

  EXPECT_TRUE(message.has_system);
  EXPECT_TRUE(message.system.has_link);
  EXPECT_EQ(message.system.link.reconnects, 2U);
  EXPECT_EQ(message.system.link.bytes_in, 10U);
  EXPECT_EQ(message.system.link.bytes_out, 20U);
  EXPECT_EQ(message.system.link.udp_drops, 4U);
  EXPECT_EQ(message.system.free_heap_bytes, 1234U);
  EXPECT_EQ(message.system.tick_overruns, 5U);
  EXPECT_EQ(std::string_view{message.system.firmware_version}, "v1");
}

TEST_F(TelemetryTest, NoConnectionsIsNoReconnects)
{
  EXPECT_EQ(assemble().system.link.reconnects, 0U);
}

TEST_F(TelemetryTest, FieldsWithoutAnOwnerStayUnset)
{
  const starfinder_Telemetry message{assemble()};

  EXPECT_FALSE(message.system.ota_confirmed);
}

TEST_F(TelemetryTest, LogLinesDroppedIsTheForwardersCount)
{
  EXPECT_EQ(assemble().system.log_lines_dropped, 0U);

  m_logLinesDropped = 136;

  EXPECT_EQ(assemble().system.log_lines_dropped, 136U);
}

TEST_F(TelemetryTest, GpsIsAbsentWithoutAFix)
{
  EXPECT_FALSE(assemble().has_gps);
}

TEST_F(TelemetryTest, MapsGps)
{
  m_gps = core::GpsFix_t{.latDeg = -33.8583333,
                         .lonDeg = 151.2125,
                         .altM = 46.9,
                         .utcUnixMs = 1'797'304'365'000,
                         .ageUs = 250'000};

  const starfinder_Telemetry message{assemble()};

  ASSERT_TRUE(message.has_gps);
  EXPECT_EQ(message.gps.lat_deg, -33.8583333);
  EXPECT_EQ(message.gps.lon_deg, 151.2125);
  EXPECT_FLOAT_EQ(message.gps.alt_m, 46.9F);
  EXPECT_EQ(message.gps.utc_unix_ms, 1'797'304'365'000);
  EXPECT_EQ(message.gps.age_us, 250'000U);
}

TEST_F(TelemetryTest, MapsConfigSourceAndUnsaved)
{
  m_config = {.source = core::ConfigSource::STORED, .unsaved = true};
  starfinder_Telemetry message{assemble()};
  EXPECT_EQ(message.system.config_source, starfinder_SystemState_ConfigSource_CONFIG_SOURCE_STORED);
  EXPECT_TRUE(message.system.config_unsaved);

  m_config = {.source = core::ConfigSource::INVALID, .unsaved = false};
  message = assemble();
  EXPECT_EQ(message.system.config_source,
            starfinder_SystemState_ConfigSource_CONFIG_SOURCE_DEFAULTS);
  EXPECT_FALSE(message.system.config_unsaved);
}

TEST(TelemetryRateTest, StartsAtTheGivenRate)
{
  core::Telemetry telemetry{"v", 20.0F};
  EXPECT_TRUE(telemetry.due(1'000'000));
  EXPECT_FALSE(telemetry.due(1'049'999));
  EXPECT_TRUE(telemetry.due(1'050'000));
}

TEST_F(TelemetryTest, CameraStateIsAssembled)
{
  m_camera = {.state = core::CameraState::LIVE_VIEW,
              .framesSent = 12,
              .framesDropped = 3,
              .photosFailed = 1,
              .settings = {.autoExposure = false, .exposureUs = 7'000, .gain = 2.0F}};

  const starfinder_Telemetry message{assemble()};

  ASSERT_TRUE(message.has_camera);
  EXPECT_EQ(message.camera.state, starfinder_CameraState_State_STATE_LIVE_VIEW);
  EXPECT_EQ(message.camera.frames_sent, 12U);
  EXPECT_EQ(message.camera.frames_dropped, 3U);
  EXPECT_EQ(message.camera.photos_failed, 1U);
  EXPECT_FALSE(message.camera.auto_exposure);
  EXPECT_EQ(message.camera.exposure_us, 7'000U);
  EXPECT_FLOAT_EQ(message.camera.gain, 2.0F);
}

TEST_F(TelemetryTest, CaptureAndIdleStatesMapToTheWire)
{
  m_camera.state = core::CameraState::CAPTURING;
  EXPECT_EQ(assemble().camera.state, starfinder_CameraState_State_STATE_CAPTURING);
  m_camera.state = core::CameraState::IDLE;
  EXPECT_EQ(assemble().camera.state, starfinder_CameraState_State_STATE_IDLE);
}

TEST_F(TelemetryTest, LongVersionIsTruncated)
{
  const core::Telemetry telemetry{std::string(60, 'x'), 10.0F};

  const starfinder_Telemetry message{
      // cppcheck-suppress ignoredReturnValue ; false positive: it initializes `message`.
      telemetry.assemble(m_control, m_link, m_config, m_gps, m_freeHeapBytes, 0, {}, {})};

  EXPECT_EQ(std::string_view{message.system.firmware_version}, std::string(47, 'x'));
}

TEST_F(TelemetryTest, EncodedMessageHasNoLengthPrefix)
{
  m_control.nowUs = 5'000'000;
  m_control.supervisor.mode = core::Mode::MANUAL;
  std::array<std::byte, starfinder_Telemetry_size> buffer{};

  const std::span<const std::byte> bytes{core::encodeTelemetry(assemble(), buffer)};

  ASSERT_FALSE(bytes.empty());
  // NOLINTBEGIN(cppcoreguidelines-pro-type-reinterpret-cast): std::byte and uint8_t alias.
  pb_istream_t stream =
      pb_istream_from_buffer(reinterpret_cast<const pb_byte_t*>(bytes.data()), bytes.size());
  // NOLINTEND(cppcoreguidelines-pro-type-reinterpret-cast)
  starfinder_Telemetry decoded = starfinder_Telemetry_init_zero;
  ASSERT_TRUE(pb_decode(&stream, &starfinder_Telemetry_msg, &decoded));
  EXPECT_EQ(decoded.telescope_time_us, 5'000'000U);
  EXPECT_EQ(decoded.mode, starfinder_Mode_MODE_MANUAL);
}

// ----- Rate -------------------------------------------------------------------------------

TEST_F(TelemetryTest, FirstCallIsDue)
{
  EXPECT_TRUE(m_telemetry.due(1'000'000));
  EXPECT_FALSE(m_telemetry.due(1'000'000));
}

TEST_F(TelemetryTest, DueOncePerPeriod)
{
  ASSERT_TRUE(m_telemetry.due(1'000'000));

  EXPECT_FALSE(m_telemetry.due(1'099'999));
  EXPECT_TRUE(m_telemetry.due(1'100'000));
}

TEST_F(TelemetryTest, LatenessDoesNotAddUp)
{
  ASSERT_TRUE(m_telemetry.due(1'000'000));

  EXPECT_TRUE(m_telemetry.due(1'105'000));
  EXPECT_FALSE(m_telemetry.due(1'199'999));
  EXPECT_TRUE(m_telemetry.due(1'200'000));
}

TEST_F(TelemetryTest, LateCallSendsOneMessageNotABurst)
{
  ASSERT_TRUE(m_telemetry.due(1'000'000));

  EXPECT_TRUE(m_telemetry.due(1'950'000));
  EXPECT_FALSE(m_telemetry.due(1'950'001));
  EXPECT_FALSE(m_telemetry.due(2'049'999));
  EXPECT_TRUE(m_telemetry.due(2'050'000));
}

TEST_F(TelemetryTest, NewRateTakesEffectAtOnce)
{
  ASSERT_TRUE(m_telemetry.due(1'000'000));

  ASSERT_TRUE(m_telemetry.setRate(50.0F).has_value());

  EXPECT_TRUE(m_telemetry.due(1'020'000));
}

TEST_F(TelemetryTest, AcceptsTheBounds)
{
  for (const float rateHz : {1.0F, 50.0F})
  {
    EXPECT_TRUE(m_telemetry.setRate(rateHz).has_value());
    EXPECT_FLOAT_EQ(m_telemetry.rateHz(), rateHz);
  }
}

TEST_F(TelemetryTest, RejectsRatesOutsideTheBounds)
{
  for (const float rateHz : {0.0F, -1.0F, 0.9F, 50.1F, std::numeric_limits<float>::quiet_NaN(),
                             std::numeric_limits<float>::infinity()})
  {
    const std::expected<void, std::string_view> result{m_telemetry.setRate(rateHz)};
    EXPECT_EQ(result.error_or("accepted"), "rate_hz") << rateHz;
    EXPECT_FLOAT_EQ(m_telemetry.rateHz(), 10.0F);
  }
}

} // namespace
