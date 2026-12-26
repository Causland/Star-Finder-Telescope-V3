/// @file
/// Thread-safe wrapper of the OTA session.

#include "runtime/ota_service.hpp"

namespace runtime
{

OtaService::OtaService(core::FirmwareUpdateTarget& target) : m_session{target}
{
  const std::scoped_lock lock{m_mutex};
  refresh();
}

core::RequestResult OtaService::start(uint64_t nowUs, uint32_t sizeBytes,
                                      const core::Sha256Digest& sha256)
{
  const std::unique_lock lock{m_mutex, std::try_to_lock};
  if (!lock.owns_lock())
  {
    // The OTA task holds the session, maybe for a deferred `abort` or `markValid`: never
    // wait for it.
    return std::unexpected{core::RejectReason::OTA_FAILED};
  }
  const auto result{m_session.start(nowUs, sizeBytes, sha256)};
  refresh();
  return result;
}

bool OtaService::tick(uint64_t nowUs, core::LinkState link)
{
  // When the OTA task holds the session, maybe for a flash operation, never wait for it: the
  // next tick that finds it free runs `step`.
  if (const std::unique_lock lock{m_mutex, std::try_to_lock}; lock.owns_lock())
  {
    m_session.step(nowUs, link);
    refresh();
  }
  return core::isActive(snapshot().state);
}

core::OtaSnapshot_t OtaService::snapshot() const
{
  const std::scoped_lock lock{m_snapshotMutex};
  return m_snapshot;
}

bool OtaService::accepting() const
{
  const std::scoped_lock lock{m_mutex};
  return m_session.accepting();
}

bool OtaService::connected(uint64_t nowUs)
{
  const std::scoped_lock lock{m_mutex};
  const bool ok{m_session.connected(nowUs)};
  refresh();
  return ok;
}

void OtaService::data(uint64_t nowUs, std::span<const std::byte> bytes)
{
  const std::scoped_lock lock{m_mutex};
  m_session.data(nowUs, bytes);
  refresh();
}

void OtaService::service()
{
  const std::scoped_lock lock{m_mutex};
  m_session.service();
  refresh();
}

bool OtaService::rebootRequested() const
{
  const std::scoped_lock lock{m_mutex};
  return m_session.rebootRequested();
}

void OtaService::refresh()
{
  const auto latest{m_session.snapshot()};
  const std::scoped_lock lock{m_snapshotMutex};
  m_snapshot = latest;
}

} // namespace runtime
