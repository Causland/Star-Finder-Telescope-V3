/// @file
/// Thread-safe wrapper of the camera service.

#include "runtime/camera_runner.hpp"

namespace runtime
{

CameraRunner::CameraRunner(core::CameraSensor& sensor, std::size_t stepBytes)
    : m_service{sensor, stepBytes}
{
  const std::scoped_lock lock{m_mutex};
  refresh();
}

core::RequestResult CameraRunner::configure(const core::CameraSettings_t& settings,
                                            core::CameraSettings_t& applied,
                                            core::CameraLimits_t& limits)
{
  const std::scoped_lock lock{m_mutex};
  const auto result{m_service.configure(settings, applied, limits)};
  refresh();
  return result;
}

core::RequestResult CameraRunner::liveView(bool enabled, float rateHz)
{
  const std::scoped_lock lock{m_mutex};
  const auto result{m_service.liveView(enabled, rateHz)};
  refresh();
  return result;
}

std::expected<uint32_t, core::RejectReason> CameraRunner::capture(uint64_t nowUs)
{
  const std::scoped_lock lock{m_mutex};
  const auto result{m_service.capture(nowUs)};
  refresh();
  return result;
}

uint16_t CameraRunner::capturePort() const
{
  const std::scoped_lock lock{m_mutex};
  return m_service.capturePort();
}

void CameraRunner::setCapturePort(uint16_t port)
{
  const std::scoped_lock lock{m_mutex};
  m_service.setCapturePort(port);
}

void CameraRunner::step(uint64_t nowUs, bool updating, core::CameraLink& link)
{
  const std::scoped_lock lock{m_mutex};
  m_service.step(nowUs, updating, link);
  refresh();
}

core::CameraSnapshot_t CameraRunner::snapshot() const
{
  const std::scoped_lock lock{m_snapshotMutex};
  return m_snapshot;
}

void CameraRunner::refresh()
{
  const auto snapshot{m_service.snapshot()};
  const std::scoped_lock lock{m_snapshotMutex};
  m_snapshot = snapshot;
}

} // namespace runtime
