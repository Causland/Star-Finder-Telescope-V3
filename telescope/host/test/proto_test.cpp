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
