/// @file
/// Wire message round trips: the nanopb code generated from proto/ encodes and decodes each
/// channel's messages, and the size bounds from the .options files hold.

#include "proto/camera.pb.h"
#include "proto/command.pb.h"
#include "proto/log.pb.h"
#include "proto/telemetry.pb.h"

#include <gtest/gtest.h>
#include <pb_decode.h>
#include <pb_encode.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace
{

/// Buffer large enough for any message in this test.
using Buffer = std::array<pb_byte_t, 2048 + 64>;

/// Encodes `message` into `buffer`; returns the encoded length, or 0 on failure.
///
/// @param[in] fields the message's nanopb descriptor.
/// @param[in] message the message.
/// @param[out] buffer the buffer to write to.
template <typename Message>
std::size_t encode(const pb_msgdesc_t* fields, const Message& message, Buffer& buffer)
{
  pb_ostream_t stream = pb_ostream_from_buffer(buffer.data(), buffer.size());
  if (!pb_encode(&stream, fields, &message))
  {
    return 0;
  }
  return stream.bytes_written;
}

/// Decodes `length` bytes of `buffer` into `message`.
///
/// @param[in] fields the message's nanopb descriptor.
/// @param[in] buffer the encoded bytes.
/// @param[in] length how many bytes of `buffer` to decode.
/// @param[out] message the decoded message.
template <typename Message>
bool decode(const pb_msgdesc_t* fields, const Buffer& buffer, std::size_t length, Message& message)
{
  pb_istream_t stream = pb_istream_from_buffer(buffer.data(), length);
  return pb_decode(&stream, fields, &message);
}

} // namespace

TEST(Proto, TrajectoryAppendRequestRoundTrips)
{
  starfinder_Request request = starfinder_Request_init_zero;
  request.which_command = starfinder_Request_trajectory_append_tag;
  auto& append = request.command.trajectory_append;
  append.trajectory_id = 7;
  append.points_count = 2;
  append.points[0] = {.t_us = 1'000'000, .az_deg = 10.5F, .el_deg = 45.0F};
  append.points[1] = {.t_us = 2'000'000, .az_deg = 11.0F, .el_deg = 45.5F};

  Buffer buffer{};
  const std::size_t length = encode(starfinder_Request_fields, request, buffer);
  ASSERT_GT(length, 0U);

  starfinder_Request decoded = starfinder_Request_init_zero;
  ASSERT_TRUE(decode(starfinder_Request_fields, buffer, length, decoded));
  ASSERT_EQ(decoded.which_command, starfinder_Request_trajectory_append_tag);
  const auto& points = decoded.command.trajectory_append.points;
  EXPECT_EQ(decoded.command.trajectory_append.trajectory_id, 7U);
  ASSERT_EQ(decoded.command.trajectory_append.points_count, 2U);
  EXPECT_EQ(points[1].t_us, 2'000'000U);
  EXPECT_FLOAT_EQ(points[1].az_deg, 11.0F);
  EXPECT_FLOAT_EQ(points[1].el_deg, 45.5F);
}

TEST(Proto, OtaBeginReplyRoundTrips)
{
  starfinder_Response response = starfinder_Response_init_zero;
  response.which_result = starfinder_Response_ota_begin_tag;
  response.result.ota_begin.port = 8004;

  Buffer buffer{};
  const std::size_t length = encode(starfinder_Response_fields, response, buffer);
  ASSERT_GT(length, 0U);

  starfinder_Response decoded = starfinder_Response_init_zero;
  ASSERT_TRUE(decode(starfinder_Response_fields, buffer, length, decoded));
  ASSERT_EQ(decoded.which_result, starfinder_Response_ota_begin_tag);
  EXPECT_EQ(decoded.result.ota_begin.port, 8004U);
}

TEST(Proto, RejectedResponseRoundTrips)
{
  starfinder_Response response = starfinder_Response_init_zero;
  response.telescope_time_us = 123'456;
  response.which_result = starfinder_Response_rejected_tag;
  response.result.rejected.reason = starfinder_RejectReason_REJECT_REASON_INVALID;
  std::strncpy(response.result.rejected.detail, "points", sizeof(response.result.rejected.detail));

  Buffer buffer{};
  const std::size_t length = encode(starfinder_Response_fields, response, buffer);
  ASSERT_GT(length, 0U);

  starfinder_Response decoded = starfinder_Response_init_zero;
  ASSERT_TRUE(decode(starfinder_Response_fields, buffer, length, decoded));
  EXPECT_EQ(decoded.telescope_time_us, 123'456U);
  ASSERT_EQ(decoded.which_result, starfinder_Response_rejected_tag);
  EXPECT_EQ(decoded.result.rejected.reason, starfinder_RejectReason_REJECT_REASON_INVALID);
  EXPECT_STREQ(decoded.result.rejected.detail, "points");
}

TEST(Proto, TelemetryOptionalFieldsKeepPresence)
{
  starfinder_Telemetry telemetry = starfinder_Telemetry_init_zero;
  telemetry.mode = starfinder_Mode_MODE_FAULT;
  telemetry.has_fault = true;
  telemetry.fault.kind = starfinder_FaultReason_Kind_KIND_FEEDBACK_LOST;
  telemetry.fault.axis = starfinder_Axis_AXIS_EL;
  telemetry.has_az = true;
  telemetry.az.angle_deg = 370.0F;
  telemetry.az.has_setpoint_deg = true;
  telemetry.az.setpoint_deg = 0.0F; // present even though zero
  telemetry.az.has_output_pulse_us = false;

  Buffer buffer{};
  const std::size_t length = encode(starfinder_Telemetry_fields, telemetry, buffer);
  ASSERT_GT(length, 0U);

  starfinder_Telemetry decoded = starfinder_Telemetry_init_zero;
  ASSERT_TRUE(decode(starfinder_Telemetry_fields, buffer, length, decoded));
  EXPECT_EQ(decoded.mode, starfinder_Mode_MODE_FAULT);
  ASSERT_TRUE(decoded.has_fault);
  EXPECT_EQ(decoded.fault.axis, starfinder_Axis_AXIS_EL);
  ASSERT_TRUE(decoded.has_az);
  EXPECT_TRUE(decoded.az.has_setpoint_deg);
  EXPECT_FALSE(decoded.az.has_output_pulse_us);
  EXPECT_FALSE(decoded.has_gps);
}

TEST(Proto, CameraConfigRoundTrip)
{
  starfinder_Request request = starfinder_Request_init_zero;
  request.which_command = starfinder_Request_camera_config_tag;
  request.command.camera_config = {.auto_exposure = false, .exposure_us = 20'000, .gain = 4.5F};

  Buffer buffer{};
  const std::size_t length = encode(starfinder_Request_fields, request, buffer);
  ASSERT_GT(length, 0U);

  starfinder_Request decoded = starfinder_Request_init_zero;
  ASSERT_TRUE(decode(starfinder_Request_fields, buffer, length, decoded));
  ASSERT_EQ(decoded.which_command, starfinder_Request_camera_config_tag);
  EXPECT_FALSE(decoded.command.camera_config.auto_exposure);
  EXPECT_EQ(decoded.command.camera_config.exposure_us, 20'000U);
  EXPECT_FLOAT_EQ(decoded.command.camera_config.gain, 4.5F);
}

TEST(Proto, CameraConfigReplyRoundTrip)
{
  starfinder_Response response = starfinder_Response_init_zero;
  response.which_result = starfinder_Response_camera_config_tag;
  response.result.camera_config = {.auto_exposure = true,
                                   .exposure_us = 1000,
                                   .gain = 2.0F,
                                   .exposure_min_us = 100,
                                   .exposure_max_us = 66'000,
                                   .gain_max = 32.0F};

  Buffer buffer{};
  const std::size_t length = encode(starfinder_Response_fields, response, buffer);
  ASSERT_GT(length, 0U);

  starfinder_Response decoded = starfinder_Response_init_zero;
  ASSERT_TRUE(decode(starfinder_Response_fields, buffer, length, decoded));
  ASSERT_EQ(decoded.which_result, starfinder_Response_camera_config_tag);
  const auto& reply = decoded.result.camera_config;
  EXPECT_TRUE(reply.auto_exposure);
  EXPECT_EQ(reply.exposure_us, 1000U);
  EXPECT_FLOAT_EQ(reply.gain, 2.0F);
  EXPECT_EQ(reply.exposure_min_us, 100U);
  EXPECT_EQ(reply.exposure_max_us, 66'000U);
  EXPECT_FLOAT_EQ(reply.gain_max, 32.0F);
}

TEST(Proto, CaptureReplyCarriesPort)
{
  starfinder_Response response = starfinder_Response_init_zero;
  response.which_result = starfinder_Response_capture_tag;
  response.result.capture = {.capture_id = 3, .port = 8006};

  Buffer buffer{};
  const std::size_t length = encode(starfinder_Response_fields, response, buffer);
  ASSERT_GT(length, 0U);

  starfinder_Response decoded = starfinder_Response_init_zero;
  ASSERT_TRUE(decode(starfinder_Response_fields, buffer, length, decoded));
  ASSERT_EQ(decoded.which_result, starfinder_Response_capture_tag);
  EXPECT_EQ(decoded.result.capture.capture_id, 3U);
  EXPECT_EQ(decoded.result.capture.port, 8006U);
}

TEST(Proto, TelemetryCarriesCameraState)
{
  starfinder_Telemetry telemetry = starfinder_Telemetry_init_zero;
  telemetry.has_camera = true;
  telemetry.camera = {.state = starfinder_CameraState_State_STATE_LIVE_VIEW,
                      .frames_sent = 10,
                      .frames_dropped = 2,
                      .photos_failed = 1,
                      .auto_exposure = false,
                      .exposure_us = 5000,
                      .gain = 3.0F};

  Buffer buffer{};
  const std::size_t length = encode(starfinder_Telemetry_fields, telemetry, buffer);
  ASSERT_GT(length, 0U);

  starfinder_Telemetry decoded = starfinder_Telemetry_init_zero;
  ASSERT_TRUE(decode(starfinder_Telemetry_fields, buffer, length, decoded));
  ASSERT_TRUE(decoded.has_camera);
  EXPECT_EQ(decoded.camera.state, starfinder_CameraState_State_STATE_LIVE_VIEW);
  EXPECT_EQ(decoded.camera.frames_sent, 10U);
  EXPECT_EQ(decoded.camera.frames_dropped, 2U);
  EXPECT_EQ(decoded.camera.photos_failed, 1U);
  EXPECT_FALSE(decoded.camera.auto_exposure);
  EXPECT_EQ(decoded.camera.exposure_us, 5000U);
  EXPECT_FLOAT_EQ(decoded.camera.gain, 3.0F);
}

TEST(Proto, ProtocolVersionIsSet)
{
  EXPECT_GT(starfinder_ProtocolVersion_PROTOCOL_VERSION_CURRENT, 0);
}

/// UDP datagrams must never need IP fragmentation: 1472 bytes is the payload of one
/// 1500-byte MTU packet.
TEST(Proto, UdpMessagesFitOneDatagram)
{
  constexpr std::size_t MAX_UDP_PAYLOAD = 1472;
  EXPECT_LE(starfinder_Telemetry_size, MAX_UDP_PAYLOAD);
  EXPECT_LE(starfinder_LogLine_size, MAX_UDP_PAYLOAD);
  EXPECT_LE(starfinder_LiveViewChunk_size, MAX_UDP_PAYLOAD);
}
