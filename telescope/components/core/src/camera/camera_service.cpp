#include "core/camera/camera_service.hpp"

#include "proto/camera.pb.h"

#include <pb_encode.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <span>

namespace core
{

namespace
{

/// Lowest manual gain: the sensor's unamplified signal.
constexpr float MIN_GAIN{1.0F};

/// Microseconds per second.
constexpr float US_PER_S{1'000'000.0F};

} // namespace

CameraService::CameraService(CameraSensor& sensor, std::size_t stepBytes)
    : m_sensor{sensor}, m_stepBytes{std::max<std::size_t>(stepBytes, 1)}, m_limits{sensor.limits()}
{
}

RequestResult CameraService::configure(const CameraSettings_t& settings, CameraSettings_t& applied,
                                       CameraLimits_t& limits)
{
  if (m_updating)
  {
    return std::unexpected{RejectReason::WRONG_MODE};
  }
  if (m_state == CameraState::CAPTURING)
  {
    return std::unexpected{RejectReason::CAMERA_BUSY};
  }
  if (std::isnan(settings.gain))
  {
    return std::unexpected{RejectReason::OUT_OF_RANGE};
  }

  // max/min rather than clamp: well defined even if a sensor reports inverted limits.
  const CameraSettings_t clamped{
      .autoExposure = settings.autoExposure,
      .exposureUs =
          std::max(m_limits.exposureMinUs, std::min(settings.exposureUs, m_limits.exposureMaxUs)),
      .gain = std::max(MIN_GAIN, std::min(settings.gain, m_limits.gainMax)),
  };
  m_pending = clamped;
  applied = clamped;
  limits = m_limits;
  return {};
}

RequestResult CameraService::liveView(bool enabled, float rateHz)
{
  if (m_updating)
  {
    return std::unexpected{RejectReason::WRONG_MODE};
  }
  if (enabled &&
      (std::isnan(rateHz) || rateHz < LIVE_VIEW_MIN_RATE_HZ || rateHz > LIVE_VIEW_MAX_RATE_HZ))
  {
    return std::unexpected{RejectReason::OUT_OF_RANGE};
  }

  if (enabled)
  {
    m_rateHz = rateHz;
  }
  const CameraState wanted{enabled ? CameraState::LIVE_VIEW : CameraState::IDLE};
  if (m_state == CameraState::CAPTURING)
  {
    m_returnState = wanted;
    return {};
  }
  if (wanted != m_state)
  {
    // Turning off abandons the frame in progress without counting it: nobody wants it.
    m_framePhase = FramePhase::NONE;
    m_nextFrameUs.reset();
    m_state = wanted;
  }
  return {};
}

std::expected<uint32_t, RejectReason> CameraService::capture(uint64_t nowUs)
{
  if (m_updating)
  {
    return std::unexpected{RejectReason::WRONG_MODE};
  }
  if (m_state == CameraState::CAPTURING)
  {
    return std::unexpected{RejectReason::CAMERA_BUSY};
  }

  if (m_framePhase != FramePhase::NONE)
  {
    dropFrame(); // the photo's capture overwrites the sensor's FIFO
  }
  m_returnState = m_state;
  m_state = CameraState::CAPTURING;
  m_capturePhase = CapturePhase::ARM;
  m_phaseStartUs = nowUs;
  ++m_captureId;
  return m_captureId;
}

uint16_t CameraService::capturePort() const
{
  return m_capturePort;
}

void CameraService::setCapturePort(uint16_t port)
{
  m_capturePort = port;
}

void CameraService::step(uint64_t nowUs, bool updating, CameraLink& link)
{
  m_updating = updating;
  if (updating)
  {
    m_returnState = CameraState::IDLE;
    if (m_state == CameraState::LIVE_VIEW)
    {
      m_state = CameraState::IDLE;
      m_framePhase = FramePhase::NONE;
    }
  }

  if (m_state != CameraState::CAPTURING)
  {
    link.refuseCaptureClients();
  }

  switch (m_state)
  {
  case CameraState::IDLE:
    applyPendingSettings();
    break;
  case CameraState::LIVE_VIEW:
    stepLiveView(nowUs, link);
    break;
  case CameraState::CAPTURING:
    stepCapture(nowUs, link);
    break;
  }
}

CameraSnapshot_t CameraService::snapshot() const
{
  CameraSnapshot_t snapshot{m_counters};
  snapshot.state = m_state;
  snapshot.settings = m_settings;
  return snapshot;
}

void CameraService::applyPendingSettings()
{
  if (!m_pending)
  {
    return;
  }
  // A failed configure is not retried; the snapshot keeps the settings last applied.
  if (m_sensor.configure(*m_pending))
  {
    m_settings = *m_pending;
  }
  m_pending.reset();
}

void CameraService::stepLiveView(uint64_t nowUs, CameraLink& link)
{
  if (m_framePhase == FramePhase::NONE)
  {
    applyPendingSettings(); // between frames, so a frame is taken with one setting
  }

  if (!m_nextFrameUs || nowUs >= *m_nextFrameUs)
  {
    const uint64_t period{periodUs()};
    const bool onSchedule{m_nextFrameUs && *m_nextFrameUs + period > nowUs};
    m_nextFrameUs = onSchedule ? *m_nextFrameUs + period : nowUs + period;
    if (m_framePhase == FramePhase::NONE && m_sensor.startCapture(Resolution::VGA_640x480))
    {
      m_framePhase = FramePhase::WAIT_SIZE;
      m_frameStartUs = nowUs;
    }
    else
    {
      // A frame is still in progress, so this period is skipped; or the start failed.
      ++m_counters.framesDropped;
    }
  }

  if (m_framePhase == FramePhase::WAIT_SIZE)
  {
    const std::optional<std::size_t> size{m_sensor.frameSize()};
    if (!size)
    {
      if (nowUs >= m_frameStartUs + LIVE_VIEW_SIZE_TIMEOUT_US)
      {
        dropFrame();
      }
      return;
    }
    if (*size == 0 || *size >= m_sensor.fifoLimitBytes())
    {
      dropFrame();
      return;
    }
    m_chunker = LiveViewChunker{m_nextFrameId, *size};
    ++m_nextFrameId;
    m_chunkIndex = 0;
    m_chunkFill = 0;
    m_framePhase = FramePhase::READ;
  }

  if (m_framePhase == FramePhase::READ)
  {
    readLiveView(link);
  }
}

void CameraService::readLiveView(CameraLink& link)
{
  const std::span<std::byte> buffer{m_buffer};
  std::size_t budget{m_stepBytes};
  while (budget > 0)
  {
    const std::size_t chunkBytes{m_chunker.chunkBytes(m_chunkIndex)};
    const std::size_t want{std::min(budget, chunkBytes - m_chunkFill)};
    const std::size_t got{std::min(want, m_sensor.read(buffer.subspan(m_chunkFill, want)))};
    if (got == 0)
    {
      dropFrame(); // the ground station discards the chunks already sent
      return;
    }
    budget -= got;
    m_chunkFill += got;
    if (m_chunkFill < chunkBytes)
    {
      continue;
    }

    std::size_t written{};
    if (!m_chunker.encode(buffer.first(chunkBytes), m_chunkIndex, m_datagram, written))
    {
      dropFrame(); // unreachable: the chunk's size and index come from the chunker
      return;
    }
    link.sendLiveView(std::span<const uint8_t>{m_datagram}.first(written));
    ++m_chunkIndex;
    m_chunkFill = 0;
    if (m_chunkIndex == m_chunker.chunkCount())
    {
      ++m_counters.framesSent;
      m_framePhase = FramePhase::NONE;
      return;
    }
  }
}

void CameraService::dropFrame()
{
  m_framePhase = FramePhase::NONE;
  ++m_counters.framesDropped;
}

void CameraService::stepCapture(uint64_t nowUs, CameraLink& link)
{
  switch (m_capturePhase)
  {
  case CapturePhase::ARM:
    applyPendingSettings();
    if (!link.captureListening(m_captureId))
    {
      endCapture(true, link);
      return;
    }
    m_capturePhase = CapturePhase::WAIT_CONNECT;
    m_phaseStartUs = nowUs;
    [[fallthrough]];
  case CapturePhase::WAIT_CONNECT:
    if (!link.captureConnected())
    {
      if (nowUs >= m_phaseStartUs + CAPTURE_CONNECT_TIMEOUT_US)
      {
        endCapture(true, link);
      }
      return;
    }
    if (!m_sensor.startCapture(Resolution::UXGA_1600x1200))
    {
      endCapture(true, link);
      return;
    }
    m_capturePhase = CapturePhase::WAIT_SIZE;
    m_phaseStartUs = nowUs;
    [[fallthrough]];
  case CapturePhase::WAIT_SIZE:
  {
    const std::optional<std::size_t> size{m_sensor.frameSize()};
    if (!size)
    {
      if (nowUs >= m_phaseStartUs + CAPTURE_CONNECT_TIMEOUT_US)
      {
        endCapture(true, link);
      }
      return;
    }
    if (!startStream(*size, nowUs))
    {
      endCapture(true, link);
      return;
    }
    m_capturePhase = CapturePhase::STREAM;
  }
    [[fallthrough]];
  case CapturePhase::STREAM:
    streamCapture(nowUs, link);
    break;
  }
}

// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): a size and a time, named so.
bool CameraService::startStream(std::size_t sizeBytes, uint64_t nowUs)
{
  if (sizeBytes == 0 || sizeBytes >= m_sensor.fifoLimitBytes() ||
      sizeBytes > std::numeric_limits<uint32_t>::max())
  {
    return false; // photo too large, or the capture failed
  }

  starfinder_CaptureHeader header = starfinder_CaptureHeader_init_zero;
  header.capture_id = m_captureId;
  header.size_bytes = static_cast<uint32_t>(sizeBytes);
  // A one-byte length prefix: the header is at most 12 bytes.
  std::array<uint8_t, starfinder_CaptureHeader_size + 1> frame{};
  static_assert(frame.size() <= LiveViewChunker::CHUNK_BYTES);
  pb_ostream_t stream = pb_ostream_from_buffer(frame.data(), frame.size());
  if (!pb_encode_ex(&stream, &starfinder_CaptureHeader_msg, &header, PB_ENCODE_DELIMITED))
  {
    return false;
  }
  std::ranges::copy(std::as_bytes(std::span{frame}.first(stream.bytes_written)), m_buffer.begin());
  m_unsentBegin = 0;
  m_unsentEnd = stream.bytes_written;
  m_captureRemaining = sizeBytes;
  m_lastProgressUs = nowUs;
  return true;
}

bool CameraService::flushUnsent(uint64_t nowUs, CameraLink& link)
{
  const std::optional<std::size_t> taken{link.sendCapture(
      std::span<const std::byte>{m_buffer}.subspan(m_unsentBegin, m_unsentEnd - m_unsentBegin))};
  if (!taken)
  {
    return false;
  }
  if (*taken > 0)
  {
    m_unsentBegin += std::min(*taken, m_unsentEnd - m_unsentBegin);
    m_lastProgressUs = nowUs;
  }
  return true;
}

void CameraService::streamCapture(uint64_t nowUs, CameraLink& link)
{
  const std::span<std::byte> buffer{m_buffer};
  std::size_t budget{m_stepBytes};
  for (;;)
  {
    if (m_unsentBegin < m_unsentEnd)
    {
      if (!flushUnsent(nowUs, link))
      {
        endCapture(true, link);
        return;
      }
      if (m_unsentBegin < m_unsentEnd)
      {
        // The link takes no more now; try again next step unless it has stalled.
        if (nowUs >= m_lastProgressUs + CAPTURE_STALL_TIMEOUT_US)
        {
          endCapture(true, link);
        }
        return;
      }
    }
    if (m_captureRemaining == 0)
    {
      endCapture(false, link);
      return;
    }
    if (budget == 0)
    {
      return;
    }
    const std::size_t want{std::min({budget, buffer.size(), m_captureRemaining})};
    const std::size_t got{std::min(want, m_sensor.read(buffer.first(want)))};
    if (got == 0)
    {
      endCapture(true, link);
      return;
    }
    budget -= got;
    m_captureRemaining -= got;
    m_unsentBegin = 0;
    m_unsentEnd = got;
  }
}

void CameraService::endCapture(bool failed, CameraLink& link)
{
  link.closeCapture();
  m_unsentBegin = 0;
  m_unsentEnd = 0;
  if (failed)
  {
    ++m_counters.photosFailed;
  }
  m_state = m_returnState;
  m_returnState = CameraState::IDLE;
  m_framePhase = FramePhase::NONE;
  m_nextFrameUs.reset(); // live view, if on, takes its next frame at once
}

uint64_t CameraService::periodUs() const
{
  return static_cast<uint64_t>(US_PER_S / m_rateHz);
}

} // namespace core
