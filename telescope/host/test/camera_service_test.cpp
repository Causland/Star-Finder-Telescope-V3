/// @file
/// CameraService runs live view and photos on a fake sensor and link.

#include "core/camera/camera_service.hpp"
#include "core/hw/camera_sensor.hpp"
#include "core/reject_reason.hpp"
#include "fakes/fake_camera_link.hpp"
#include "fakes/fake_camera_sensor.hpp"
#include "proto/camera.pb.h"

#include <gtest/gtest.h>
#include <pb_decode.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <limits>
#include <optional>
#include <span>
#include <vector>

namespace
{

using core::CameraState;
using core::RejectReason;

constexpr uint64_t PERIOD_5HZ_US = 200'000;

/// Decode one live-view datagram.
///
/// @param[in] datagram the encoded chunk.
starfinder_LiveViewChunk decodeChunk(const std::vector<uint8_t>& datagram)
{
  starfinder_LiveViewChunk chunk = starfinder_LiveViewChunk_init_zero;
  pb_istream_t stream = pb_istream_from_buffer(datagram.data(), datagram.size());
  EXPECT_TRUE(pb_decode(&stream, starfinder_LiveViewChunk_fields, &chunk));
  return chunk;
}

/// A capture stream split into its header and the bytes after it.
struct CaptureStream_t
{
  starfinder_CaptureHeader header;
  std::vector<std::byte> body;
};

/// Split a capture stream into its length-delimited header and the rest.
///
/// @param[in] bytes every byte of the stream.
std::optional<CaptureStream_t> parseCapture(const std::vector<std::byte>& bytes)
{
  const auto* data = reinterpret_cast<const uint8_t*>(bytes.data());
  pb_istream_t stream = pb_istream_from_buffer(data, bytes.size());
  CaptureStream_t result{.header = starfinder_CaptureHeader_init_zero, .body = {}};
  if (!pb_decode_ex(&stream, starfinder_CaptureHeader_fields, &result.header, PB_DECODE_DELIMITED))
  {
    return std::nullopt;
  }
  const std::size_t headerBytes = bytes.size() - stream.bytes_left;
  result.body.assign(bytes.begin() + static_cast<std::ptrdiff_t>(headerBytes), bytes.end());
  return result;
}

class CameraServiceTest : public ::testing::Test
{
protected:
  /// Step until the photo in progress ends, one µs apart from `startUs`; at most 200 steps.
  ///
  /// @param[in,out] service the service taking the photo.
  /// @param[in] startUs the time of the first step, in µs.
  ///
  /// @return the time of the last step.
  uint64_t stepUntilCaptureEnds(core::CameraService& service, uint64_t startUs)
  {
    uint64_t now = startUs;
    for (int i = 0; i < 200 && service.snapshot().state == CameraState::CAPTURING; ++i)
    {
      service.step(now, false, m_link);
      ++now;
    }
    EXPECT_NE(service.snapshot().state, CameraState::CAPTURING);
    return now;
  }

  test::FakeCameraSensor m_sensor{};
  test::FakeCameraLink m_link{};
};

} // namespace

TEST_F(CameraServiceTest, StartsIdleWithAutoExposure)
{
  const core::CameraService service{m_sensor};
  const core::CameraSnapshot_t snapshot = service.snapshot();
  EXPECT_EQ(snapshot.state, CameraState::IDLE);
  EXPECT_TRUE(snapshot.settings.autoExposure);
  EXPECT_EQ(snapshot.framesSent, 0U);
  EXPECT_EQ(snapshot.framesDropped, 0U);
  EXPECT_EQ(snapshot.photosFailed, 0U);
}

TEST_F(CameraServiceTest, ReportsTheCapturePortSet)
{
  core::CameraService service{m_sensor};
  service.setCapturePort(8006);
  EXPECT_EQ(service.capturePort(), 8006);
}

// ----- Live view ------------------------------------------------------------------------------

TEST_F(CameraServiceTest, LiveViewSendsWholeFramesAtRate)
{
  m_sensor.vgaBytes = 2000;
  core::CameraService service{m_sensor};
  ASSERT_TRUE(service.liveView(true, 5.0F));
  EXPECT_EQ(m_sensor.startCalls, 0) << "liveView itself must not touch the sensor";
  EXPECT_EQ(service.snapshot().state, CameraState::LIVE_VIEW);

  service.step(0, false, m_link);
  EXPECT_EQ(m_sensor.lastResolution, core::Resolution::VGA_640x480);
  ASSERT_EQ(m_link.datagrams.size(), 2U);
  const starfinder_LiveViewChunk first = decodeChunk(m_link.datagrams[0]);
  const starfinder_LiveViewChunk second = decodeChunk(m_link.datagrams[1]);
  EXPECT_EQ(first.frame_id, 0U);
  EXPECT_EQ(first.chunk_index, 0U);
  EXPECT_EQ(first.chunk_count, 2U);
  EXPECT_EQ(first.data.size, 1400U);
  EXPECT_EQ(second.frame_id, 0U);
  EXPECT_EQ(second.chunk_index, 1U);
  EXPECT_EQ(second.data.size, 600U);
  EXPECT_TRUE(std::all_of(first.data.bytes, first.data.bytes + first.data.size,
                          [](uint8_t b) { return b == 0xAB; }));

  service.step(PERIOD_5HZ_US / 2, false, m_link);
  EXPECT_EQ(m_sensor.startCalls, 1) << "no new frame before the period";
  EXPECT_EQ(m_link.datagrams.size(), 2U);

  service.step(PERIOD_5HZ_US, false, m_link);
  EXPECT_EQ(m_sensor.startCalls, 2);
  ASSERT_EQ(m_link.datagrams.size(), 4U);
  EXPECT_EQ(decodeChunk(m_link.datagrams[2]).frame_id, 1U);
  EXPECT_EQ(service.snapshot().framesSent, 2U);
  EXPECT_EQ(service.snapshot().framesDropped, 0U);
}

TEST_F(CameraServiceTest, SkippedPeriodCountsDropped)
{
  m_sensor.neverFinish = true;
  core::CameraService service{m_sensor};
  ASSERT_TRUE(service.liveView(true, 5.0F));

  service.step(0, false, m_link);
  EXPECT_EQ(m_sensor.startCalls, 1);
  service.step(PERIOD_5HZ_US, false, m_link);
  EXPECT_EQ(service.snapshot().framesDropped, 1U);
  service.step(2 * PERIOD_5HZ_US, false, m_link);
  EXPECT_EQ(service.snapshot().framesDropped, 2U);
  EXPECT_EQ(m_sensor.startCalls, 1) << "no frame starts while one is in progress";

  m_sensor.neverFinish = false;
  service.step((2 * PERIOD_5HZ_US) + 1, false, m_link);
  EXPECT_EQ(service.snapshot().framesSent, 1U);
  EXPECT_EQ(service.snapshot().framesDropped, 2U);
}

TEST_F(CameraServiceTest, LiveViewRestartsAfterAFrameThatNeverFinishes)
{
  m_sensor.neverFinish = true;
  core::CameraService service{m_sensor};
  ASSERT_TRUE(service.liveView(true, 5.0F));
  service.step(0, false, m_link);
  service.step(core::LIVE_VIEW_SIZE_TIMEOUT_US - 1, false, m_link);
  EXPECT_EQ(m_sensor.startCalls, 1) << "a slow frame is waited for";

  service.step(core::LIVE_VIEW_SIZE_TIMEOUT_US, false, m_link);
  m_sensor.neverFinish = false;
  service.step(core::LIVE_VIEW_SIZE_TIMEOUT_US + PERIOD_5HZ_US, false, m_link);
  EXPECT_EQ(m_sensor.startCalls, 2);
  EXPECT_EQ(service.snapshot().framesSent, 1U);
}

TEST_F(CameraServiceTest, StepReadsAtMostStepBytes)
{
  m_sensor.vgaBytes = 3000;
  m_sensor.uxgaBytes = 5000;
  core::CameraService service{m_sensor, 1000};
  ASSERT_TRUE(service.liveView(true, 1.0F));

  service.step(0, false, m_link);
  EXPECT_EQ(m_sensor.bytesRead, 1000U);
  EXPECT_EQ(m_link.datagrams.size(), 0U);
  service.step(1, false, m_link);
  EXPECT_EQ(m_sensor.bytesRead, 2000U);
  EXPECT_EQ(m_link.datagrams.size(), 1U) << "a chunk is sent once its bytes are read";
  service.step(2, false, m_link);
  EXPECT_EQ(m_sensor.bytesRead, 3000U);
  EXPECT_EQ(m_link.datagrams.size(), 3U);
  EXPECT_EQ(service.snapshot().framesSent, 1U);

  ASSERT_TRUE(service.capture(3).has_value());
  std::size_t before = m_sensor.bytesRead;
  for (uint64_t now = 3; service.snapshot().state == CameraState::CAPTURING && now < 100; ++now)
  {
    service.step(now, false, m_link);
    EXPECT_LE(m_sensor.bytesRead - before, 1000U);
    before = m_sensor.bytesRead;
  }
  EXPECT_EQ(service.snapshot().photosFailed, 0U);
  EXPECT_EQ(m_sensor.bytesRead, 8000U);
}

TEST_F(CameraServiceTest, SensorFailureMidFrameDropsFrame)
{
  m_sensor.vgaBytes = 3000;
  m_sensor.failAfterBytes = 2000;
  core::CameraService service{m_sensor};
  ASSERT_TRUE(service.liveView(true, 5.0F));

  service.step(0, false, m_link);
  EXPECT_EQ(m_link.datagrams.size(), 1U) << "the chunk read before the failure was sent";
  EXPECT_EQ(service.snapshot().framesSent, 0U);
  EXPECT_EQ(service.snapshot().framesDropped, 1U);

  m_sensor.failAfterBytes.reset();
  service.step(PERIOD_5HZ_US, false, m_link);
  ASSERT_EQ(m_link.datagrams.size(), 4U);
  EXPECT_EQ(decodeChunk(m_link.datagrams[1]).frame_id, 1U) << "the next frame has a new ID";
  EXPECT_EQ(service.snapshot().framesSent, 1U);
  EXPECT_EQ(service.snapshot().framesDropped, 1U);
}

TEST_F(CameraServiceTest, FailedStartOrEmptyFrameCountsDropped)
{
  m_sensor.failStart = true;
  core::CameraService service{m_sensor};
  ASSERT_TRUE(service.liveView(true, 5.0F));
  service.step(0, false, m_link);
  EXPECT_EQ(service.snapshot().framesDropped, 1U);

  m_sensor.failStart = false;
  m_sensor.vgaBytes = 0;
  service.step(PERIOD_5HZ_US, false, m_link);
  EXPECT_EQ(service.snapshot().framesDropped, 2U);
  EXPECT_TRUE(m_link.datagrams.empty());

  m_sensor.vgaBytes = 2000;
  service.step(2 * PERIOD_5HZ_US, false, m_link);
  EXPECT_EQ(service.snapshot().framesSent, 1U);
}

TEST_F(CameraServiceTest, LiveViewRateOutOfRangeRefused)
{
  core::CameraService service{m_sensor};
  EXPECT_EQ(service.liveView(true, 0.5F), std::unexpected{RejectReason::OUT_OF_RANGE});
  EXPECT_EQ(service.liveView(true, 10.5F), std::unexpected{RejectReason::OUT_OF_RANGE});
  EXPECT_EQ(service.liveView(true, std::numeric_limits<float>::quiet_NaN()),
            std::unexpected{RejectReason::OUT_OF_RANGE});
  EXPECT_EQ(service.snapshot().state, CameraState::IDLE);

  EXPECT_TRUE(service.liveView(true, 1.0F).has_value());
  EXPECT_TRUE(service.liveView(true, 10.0F).has_value());
  EXPECT_TRUE(service.liveView(false, 0.0F).has_value()) << "the rate is ignored when off";
  EXPECT_EQ(service.snapshot().state, CameraState::IDLE);
}

TEST_F(CameraServiceTest, LiveViewOffAbandonsTheFrameInProgress)
{
  m_sensor.vgaBytes = 3000;
  core::CameraService service{m_sensor, 1000};
  ASSERT_TRUE(service.liveView(true, 5.0F));
  service.step(0, false, m_link);
  ASSERT_TRUE(service.liveView(false, 0.0F));
  service.step(1, false, m_link);
  EXPECT_EQ(m_sensor.bytesRead, 1000U);
  EXPECT_EQ(service.snapshot().state, CameraState::IDLE);
}

// ----- Photos ---------------------------------------------------------------------------------

TEST_F(CameraServiceTest, CaptureFromIdleReturnsToIdle)
{
  core::CameraService service{m_sensor};
  const auto id = service.capture(0);
  ASSERT_TRUE(id.has_value());
  EXPECT_EQ(service.snapshot().state, CameraState::CAPTURING);
  EXPECT_EQ(m_link.listenCalls, 0) << "capture itself must not touch the link";

  stepUntilCaptureEnds(service, 0);
  EXPECT_EQ(m_link.lastListenId, *id);
  EXPECT_EQ(m_sensor.lastResolution, core::Resolution::UXGA_1600x1200);
  EXPECT_EQ(m_link.closeCalls, 1);
  EXPECT_EQ(service.snapshot().state, CameraState::IDLE);
  EXPECT_EQ(service.snapshot().photosFailed, 0U);
}

TEST_F(CameraServiceTest, CaptureFromLiveViewReturnsToLiveView)
{
  core::CameraService service{m_sensor};
  ASSERT_TRUE(service.liveView(true, 5.0F));
  service.step(0, false, m_link);
  ASSERT_EQ(service.snapshot().framesSent, 1U);

  ASSERT_TRUE(service.capture(10).has_value());
  const uint64_t end = stepUntilCaptureEnds(service, 10);
  EXPECT_EQ(service.snapshot().state, CameraState::LIVE_VIEW);
  EXPECT_EQ(service.snapshot().photosFailed, 0U);

  const std::size_t datagramsBefore = m_link.datagrams.size();
  service.step(end, false, m_link);
  EXPECT_EQ(m_sensor.lastResolution, core::Resolution::VGA_640x480) << "live view re-armed";
  EXPECT_GT(m_link.datagrams.size(), datagramsBefore);
  EXPECT_EQ(service.snapshot().framesSent, 2U);
}

TEST_F(CameraServiceTest, CaptureDuringALiveViewFrameDropsIt)
{
  m_sensor.vgaBytes = 3000;
  core::CameraService service{m_sensor, 1000};
  ASSERT_TRUE(service.liveView(true, 5.0F));
  service.step(0, false, m_link);
  ASSERT_TRUE(service.capture(1).has_value());
  EXPECT_EQ(service.snapshot().framesDropped, 1U);
}

TEST_F(CameraServiceTest, CaptureWhileCapturingIsBusy)
{
  core::CameraService service{m_sensor};
  const auto first = service.capture(0);
  ASSERT_TRUE(first.has_value());
  EXPECT_EQ(service.capture(1), std::unexpected{RejectReason::CAMERA_BUSY});

  stepUntilCaptureEnds(service, 1);
  const auto second = service.capture(1000);
  ASSERT_TRUE(second.has_value());
  EXPECT_NE(*second, *first);
}

TEST_F(CameraServiceTest, CaptureConnectTimeoutFails)
{
  m_link.connected = false;
  core::CameraService service{m_sensor};
  ASSERT_TRUE(service.capture(0).has_value());

  service.step(0, false, m_link);
  EXPECT_EQ(m_link.listenCalls, 1);
  service.step(core::CAPTURE_CONNECT_TIMEOUT_US - 1, false, m_link);
  EXPECT_EQ(service.snapshot().state, CameraState::CAPTURING);
  service.step(core::CAPTURE_CONNECT_TIMEOUT_US, false, m_link);
  EXPECT_EQ(service.snapshot().state, CameraState::IDLE);
  EXPECT_EQ(service.snapshot().photosFailed, 1U);
  EXPECT_EQ(m_link.closeCalls, 1);
  EXPECT_EQ(m_sensor.startCalls, 0);
}

TEST_F(CameraServiceTest, CaptureClientsAreRefusedOnlyBetweenPhotos)
{
  m_link.connected = false;
  core::CameraService service{m_sensor};
  service.step(0, false, m_link);
  EXPECT_EQ(m_link.refuseCalls, 1);
  ASSERT_TRUE(service.liveView(true, 5.0F));
  service.step(1, false, m_link);
  EXPECT_EQ(m_link.refuseCalls, 2);

  // The photo's own client can be waiting from the moment the capture is accepted.
  ASSERT_TRUE(service.capture(2).has_value());
  service.step(2, false, m_link);
  service.step(3, false, m_link);
  EXPECT_EQ(m_link.refuseCalls, 2);
}

TEST_F(CameraServiceTest, CaptureListenFailureFails)
{
  m_link.failListen = true;
  core::CameraService service{m_sensor};
  ASSERT_TRUE(service.capture(0).has_value());
  service.step(0, false, m_link);
  EXPECT_EQ(service.snapshot().state, CameraState::IDLE);
  EXPECT_EQ(service.snapshot().photosFailed, 1U);
  EXPECT_EQ(m_link.closeCalls, 1);
}

TEST_F(CameraServiceTest, CaptureTooLargeFails)
{
  core::CameraService service{m_sensor};
  m_sensor.uxgaBytes = m_sensor.fifoLimit;
  ASSERT_TRUE(service.capture(0).has_value());
  stepUntilCaptureEnds(service, 0);
  EXPECT_EQ(service.snapshot().photosFailed, 1U);

  m_sensor.uxgaBytes = 0;
  ASSERT_TRUE(service.capture(1000).has_value());
  stepUntilCaptureEnds(service, 1000);
  EXPECT_EQ(service.snapshot().photosFailed, 2U);
  EXPECT_TRUE(m_link.captureBytes.empty()) << "no header is sent for a failed size";
  EXPECT_EQ(m_link.closeCalls, 2);

  m_sensor.uxgaBytes = m_sensor.fifoLimit - 1;
  ASSERT_TRUE(service.capture(2000).has_value());
  stepUntilCaptureEnds(service, 2000);
  EXPECT_EQ(service.snapshot().photosFailed, 2U) << "just under the limit fits";
}

TEST_F(CameraServiceTest, CaptureSizeNeverKnownFails)
{
  m_sensor.neverFinish = true;
  core::CameraService service{m_sensor};
  ASSERT_TRUE(service.capture(0).has_value());
  service.step(0, false, m_link);
  service.step(core::CAPTURE_CONNECT_TIMEOUT_US - 1, false, m_link);
  EXPECT_EQ(service.snapshot().state, CameraState::CAPTURING);
  service.step(core::CAPTURE_CONNECT_TIMEOUT_US, false, m_link);
  EXPECT_EQ(service.snapshot().state, CameraState::IDLE);
  EXPECT_EQ(service.snapshot().photosFailed, 1U);
}

TEST_F(CameraServiceTest, CaptureConnectionLostFails)
{
  m_link.failCaptureAfterBytes = 10000;
  core::CameraService service{m_sensor};
  ASSERT_TRUE(service.liveView(true, 5.0F));
  ASSERT_TRUE(service.capture(0).has_value());
  stepUntilCaptureEnds(service, 0);
  EXPECT_EQ(service.snapshot().photosFailed, 1U);
  EXPECT_EQ(m_link.closeCalls, 1);
  EXPECT_EQ(service.snapshot().state, CameraState::LIVE_VIEW);
  EXPECT_LT(m_sensor.bytesRead, m_sensor.uxgaBytes) << "reading stops at the failure";
}

TEST_F(CameraServiceTest, CaptureSensorFailureFails)
{
  m_sensor.failAfterBytes = 10000;
  core::CameraService service{m_sensor};
  ASSERT_TRUE(service.capture(0).has_value());
  stepUntilCaptureEnds(service, 0);
  EXPECT_EQ(service.snapshot().photosFailed, 1U);
  EXPECT_EQ(m_link.closeCalls, 1);
  EXPECT_EQ(service.snapshot().state, CameraState::IDLE);
}

TEST_F(CameraServiceTest, CaptureStreamIsHeaderThenExactBytes)
{
  m_sensor.uxgaBytes = 50000;
  core::CameraService service{m_sensor};
  const auto id = service.capture(0);
  ASSERT_TRUE(id.has_value());
  stepUntilCaptureEnds(service, 0);

  const auto stream = parseCapture(m_link.captureBytes);
  ASSERT_TRUE(stream.has_value());
  EXPECT_EQ(stream->header.capture_id, *id);
  EXPECT_EQ(stream->header.size_bytes, 50000U);
  ASSERT_EQ(stream->body.size(), 50000U);
  EXPECT_TRUE(std::ranges::all_of(stream->body, [](std::byte b) { return b == std::byte{0xAB}; }));
}

TEST_F(CameraServiceTest, CapturePartialSendsResumeAcrossSteps)
{
  m_sensor.uxgaBytes = 50000;
  m_link.maxTakePerCall = 1000; // a slow client: less than one step's bytes per call
  core::CameraService service{m_sensor};
  const auto id = service.capture(0);
  ASSERT_TRUE(id.has_value());
  service.step(0, false, m_link);
  EXPECT_EQ(service.snapshot().state, CameraState::CAPTURING);
  EXPECT_LE(m_sensor.bytesRead, core::CAMERA_STEP_BYTES) << "each step reads one budget at most";

  m_link.maxTakePerCall = 0; // the client's buffer is full: nothing is read meanwhile
  const std::size_t readBefore = m_sensor.bytesRead;
  const std::size_t sentBefore = m_link.captureBytes.size();
  service.step(1, false, m_link);
  EXPECT_EQ(m_sensor.bytesRead, readBefore) << "the unsent bytes are sent before reading more";
  EXPECT_EQ(m_link.captureBytes.size(), sentBefore);

  m_link.maxTakePerCall = 777; // an odd size, to split chunks and the header
  uint64_t now = 2;
  for (int i = 0; i < 1000 && service.snapshot().state == CameraState::CAPTURING; ++i)
  {
    service.step(now++, false, m_link);
  }
  EXPECT_EQ(service.snapshot().state, CameraState::IDLE);
  EXPECT_EQ(service.snapshot().photosFailed, 0U);
  const auto stream = parseCapture(m_link.captureBytes);
  ASSERT_TRUE(stream.has_value());
  EXPECT_EQ(stream->header.capture_id, *id);
  EXPECT_EQ(stream->header.size_bytes, 50000U);
  ASSERT_EQ(stream->body.size(), 50000U);
  EXPECT_TRUE(std::ranges::all_of(stream->body, [](std::byte b) { return b == std::byte{0xAB}; }));
}

TEST_F(CameraServiceTest, CaptureHeaderBlockedWaitsThenStreams)
{
  m_link.maxTakePerCall = 0;
  core::CameraService service{m_sensor};
  ASSERT_TRUE(service.capture(0).has_value());
  service.step(0, false, m_link);
  EXPECT_TRUE(m_link.captureBytes.empty());
  EXPECT_EQ(m_sensor.bytesRead, 0U) << "nothing is read until the header is sent";

  m_link.maxTakePerCall.reset();
  stepUntilCaptureEnds(service, 1);
  EXPECT_EQ(service.snapshot().photosFailed, 0U);
  const auto stream = parseCapture(m_link.captureBytes);
  ASSERT_TRUE(stream.has_value());
  EXPECT_EQ(stream->body.size(), m_sensor.uxgaBytes);
}

TEST_F(CameraServiceTest, CaptureStalledClientFails)
{
  core::CameraService service{m_sensor};
  ASSERT_TRUE(service.liveView(true, 5.0F));
  ASSERT_TRUE(service.capture(0).has_value());
  service.step(0, false, m_link); // header and the first budget sent
  m_link.maxTakePerCall = 0;      // the client stops reading
  service.step(1, false, m_link); // a chunk is read, none of it taken
  service.step(core::CAPTURE_STALL_TIMEOUT_US - 1, false, m_link);
  EXPECT_EQ(service.snapshot().state, CameraState::CAPTURING);
  service.step(core::CAPTURE_STALL_TIMEOUT_US, false, m_link);
  EXPECT_EQ(service.snapshot().state, CameraState::LIVE_VIEW);
  EXPECT_EQ(service.snapshot().photosFailed, 1U);
  EXPECT_EQ(m_link.closeCalls, 1);
}

TEST_F(CameraServiceTest, CaptureProgressResetsTheStallClock)
{
  core::CameraService service{m_sensor};
  ASSERT_TRUE(service.capture(0).has_value());
  service.step(0, false, m_link);
  m_link.maxTakePerCall = 0;
  service.step(core::CAPTURE_STALL_TIMEOUT_US - 1, false, m_link);
  m_link.maxTakePerCall = 1; // one byte of progress
  service.step(core::CAPTURE_STALL_TIMEOUT_US - 1, false, m_link);
  m_link.maxTakePerCall = 0;
  service.step(2 * core::CAPTURE_STALL_TIMEOUT_US - 2, false, m_link);
  EXPECT_EQ(service.snapshot().state, CameraState::CAPTURING);
  service.step(2 * core::CAPTURE_STALL_TIMEOUT_US - 1, false, m_link);
  EXPECT_EQ(service.snapshot().state, CameraState::IDLE);
  EXPECT_EQ(service.snapshot().photosFailed, 1U);
}

TEST_F(CameraServiceTest, CaptureStallTimeoutIsFiveSeconds)
{
  EXPECT_EQ(core::CAPTURE_STALL_TIMEOUT_US, 5'000'000U);
}

// ----- Updating -------------------------------------------------------------------------------

TEST_F(CameraServiceTest, UpdatingStopsLiveViewAndRefusesCommands)
{
  core::CameraService service{m_sensor};
  ASSERT_TRUE(service.liveView(true, 5.0F));
  service.step(0, true, m_link);
  EXPECT_EQ(service.snapshot().state, CameraState::IDLE);
  EXPECT_EQ(m_sensor.startCalls, 0);

  core::CameraSettings_t applied{};
  core::CameraLimits_t limits{};
  EXPECT_EQ(service.liveView(true, 5.0F), std::unexpected{RejectReason::WRONG_MODE});
  EXPECT_EQ(service.capture(1), std::unexpected{RejectReason::WRONG_MODE});
  EXPECT_EQ(service.configure({}, applied, limits), std::unexpected{RejectReason::WRONG_MODE});

  service.step(2, false, m_link);
  EXPECT_TRUE(service.liveView(true, 5.0F).has_value());
  EXPECT_TRUE(service.configure({}, applied, limits).has_value());
}

TEST_F(CameraServiceTest, UpdatingDuringAPhotoForgetsLiveView)
{
  core::CameraService service{m_sensor};
  ASSERT_TRUE(service.liveView(true, 5.0F));
  ASSERT_TRUE(service.capture(0).has_value());
  service.step(0, true, m_link);
  stepUntilCaptureEnds(service, 1);
  EXPECT_EQ(service.snapshot().state, CameraState::IDLE);
}

// ----- Settings -------------------------------------------------------------------------------

TEST_F(CameraServiceTest, ConfigureWhileCapturingIsBusy)
{
  core::CameraService service{m_sensor};
  ASSERT_TRUE(service.capture(0).has_value());
  core::CameraSettings_t applied{};
  core::CameraLimits_t limits{};
  EXPECT_EQ(service.configure({}, applied, limits), std::unexpected{RejectReason::CAMERA_BUSY});
}

TEST_F(CameraServiceTest, ConfigureReturnsAppliedAndLimits)
{
  core::CameraService service{m_sensor};
  core::CameraSettings_t applied{};
  core::CameraLimits_t limits{};

  ASSERT_TRUE(
      service
          .configure({.autoExposure = false, .exposureUs = 100'000, .gain = 50.0F}, applied, limits)
          .has_value());
  EXPECT_FALSE(applied.autoExposure);
  EXPECT_EQ(applied.exposureUs, 66000U);
  EXPECT_FLOAT_EQ(applied.gain, 32.0F);
  EXPECT_EQ(limits.exposureMinUs, 100U);
  EXPECT_EQ(limits.exposureMaxUs, 66000U);
  EXPECT_FLOAT_EQ(limits.gainMax, 32.0F);
  EXPECT_EQ(m_sensor.configureCalls, 0) << "configure itself must not touch the sensor";

  service.step(0, false, m_link);
  EXPECT_EQ(m_sensor.configureCalls, 1);
  EXPECT_FALSE(m_sensor.lastSettings.autoExposure);
  EXPECT_EQ(m_sensor.lastSettings.exposureUs, 66000U);
  EXPECT_FLOAT_EQ(m_sensor.lastSettings.gain, 32.0F);
  EXPECT_EQ(service.snapshot().settings.exposureUs, 66000U);
  service.step(1, false, m_link);
  EXPECT_EQ(m_sensor.configureCalls, 1) << "settings are applied once";

  ASSERT_TRUE(
      service.configure({.autoExposure = false, .exposureUs = 10, .gain = 0.5F}, applied, limits)
          .has_value());
  EXPECT_EQ(applied.exposureUs, 100U);
  EXPECT_FLOAT_EQ(applied.gain, 1.0F);

  EXPECT_EQ(service.configure({.autoExposure = false,
                               .exposureUs = 1000,
                               .gain = std::numeric_limits<float>::quiet_NaN()},
                              applied, limits),
            std::unexpected{RejectReason::OUT_OF_RANGE});
}

TEST_F(CameraServiceTest, FailedConfigureKeepsThePreviousSettings)
{
  m_sensor.failConfigure = true;
  core::CameraService service{m_sensor};
  core::CameraSettings_t applied{};
  core::CameraLimits_t limits{};
  ASSERT_TRUE(
      service.configure({.autoExposure = false, .exposureUs = 1000, .gain = 2.0F}, applied, limits)
          .has_value());
  service.step(0, false, m_link);
  EXPECT_TRUE(service.snapshot().settings.autoExposure);
  service.step(1, false, m_link);
  EXPECT_EQ(m_sensor.configureCalls, 1) << "a failed configure is not retried";
}

TEST_F(CameraServiceTest, PendingSettingsApplyBeforeThePhoto)
{
  core::CameraService service{m_sensor};
  core::CameraSettings_t applied{};
  core::CameraLimits_t limits{};
  ASSERT_TRUE(
      service.configure({.autoExposure = false, .exposureUs = 1000, .gain = 2.0F}, applied, limits)
          .has_value());
  ASSERT_TRUE(service.capture(0).has_value());
  service.step(0, false, m_link);
  EXPECT_EQ(m_sensor.configureCalls, 1);
  EXPECT_FALSE(service.snapshot().settings.autoExposure);
}
