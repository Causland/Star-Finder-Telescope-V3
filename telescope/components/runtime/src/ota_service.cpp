/// @file
/// Thread-safe wrapper of the OTA session.

#include "runtime/ota_service.hpp"

#include <utility>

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
    // wait for it. The supervisor already entered Updating, so the next tick reports this.
    m_startRefused = true;
    return std::unexpected{core::RejectReason::OTA_FAILED};
  }
  const auto result{m_session.start(nowUs, sizeBytes, sha256)};
  if (!result)
  {
    // The session may refuse without a failure of its own to report (e.g. one still in
    // `FAILED` that a contended tick already reported); the next tick reports this one.
    m_startRefused = true;
  }
  refresh();
  return result;
}

bool OtaService::tick(uint64_t nowUs, core::LinkState link)
{
  // A refused start and a session failure pending together are one report.
  const bool startRefused{std::exchange(m_startRefused, false)};
  const std::unique_lock lock{m_mutex, std::try_to_lock};
  if (!lock.owns_lock())
  {
    // The OTA task holds the session, maybe for a flash operation: never wait for it.
    const bool failed{m_failureUnreported.exchange(false)};
    if (failed)
    {
      m_failureReportedEarly = true;
    }
    return startRefused || failed;
  }

  bool failed{m_session.step(nowUs, link)};
  if (failed)
  {
    // `FAILED` is left only here, so this is the report of any failure noted earlier.
    m_failureNoted = false;
    m_failureUnreported = false;
    failed = !m_failureReportedEarly;
    m_failureReportedEarly = false;
  }
  refresh();
  return startRefused || failed;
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
  const auto snapshot{m_session.snapshot()};
  if (snapshot.state == core::OtaState::FAILED && !m_failureNoted)
  {
    m_failureNoted = true;
    m_failureUnreported = true;
  }
  const std::scoped_lock lock{m_snapshotMutex};
  m_snapshot = snapshot;
}

} // namespace runtime
