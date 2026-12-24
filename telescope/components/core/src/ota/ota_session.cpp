/// @file
/// Over-the-air update session.

#include "core/ota/ota_session.hpp"

namespace core
{

OtaSession::OtaSession(FirmwareUpdateTarget& target)
    : m_target(target), m_bootedPendingVerify(target.pendingVerify()),
      m_confirmed(!m_bootedPendingVerify)
{
}

// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): time and size have unit-named params.
RequestResult OtaSession::start(uint64_t nowUs, uint32_t sizeBytes, const Sha256Digest& sha256)
{
  if (m_state != OtaState::IDLE || m_abortPending)
  {
    if (m_state == OtaState::IDLE)
    {
      fail(OtaFailure::BEGIN);
    }
    return std::unexpected{RejectReason::OTA_FAILED};
  }
  if (sizeBytes == 0 || sizeBytes > m_target.slotSizeBytes())
  {
    fail(OtaFailure::BEGIN);
    return std::unexpected{RejectReason::OTA_FAILED};
  }

  m_state = OtaState::RECEIVING;
  m_lastFailure = OtaFailure::NONE;
  m_size = sizeBytes;
  m_received = 0;
  m_sha256 = sha256;
  m_lastDataUs = nowUs;
  m_rebootRequested = false;
  return {};
}

bool OtaSession::step(uint64_t nowUs, LinkState link)
{
  if (m_state == OtaState::RECEIVING)
  {
    // The OTA task may stamp data after the tick sampled `nowUs`; an earlier `nowUs` is not a
    // timeout.
    if (nowUs > m_lastDataUs && nowUs - m_lastDataUs > OTA_INACTIVITY_TIMEOUT_US)
    {
      fail(OtaFailure::TIMEOUT);
    }
    else if (link != LinkState::CONNECTED)
    {
      fail(OtaFailure::LINK);
    }
  }

  // Confirm on each connect until confirmed; a failed `markValid` waits for the next one.
  if (link == LinkState::CONNECTED && m_lastLink != LinkState::CONNECTED && !m_confirmed)
  {
    m_markValidPending = true;
  }
  m_lastLink = link;

  if (m_state == OtaState::FAILED)
  {
    m_state = OtaState::IDLE;
    return true;
  }
  return false;
}

bool OtaSession::connected(uint64_t nowUs)
{
  if (m_state != OtaState::RECEIVING)
  {
    return false;
  }
  if (m_opened)
  {
    // The first client hung up mid-image; the bytes it sent cannot be resumed.
    fail(OtaFailure::LINK);
    return false;
  }
  m_lastDataUs = nowUs;
  if (!m_target.begin())
  {
    fail(OtaFailure::BEGIN);
    return false;
  }
  m_opened = true;
  return true;
}

void OtaSession::data(uint64_t nowUs, std::span<const std::byte> bytes)
{
  if (m_state != OtaState::RECEIVING || !m_opened)
  {
    return;
  }
  m_lastDataUs = nowUs;

  if (bytes.size() > m_size - m_received)
  {
    fail(OtaFailure::TOO_LONG);
    return;
  }
  if (!m_target.write(bytes))
  {
    fail(OtaFailure::WRITE);
    return;
  }
  m_received += static_cast<uint32_t>(bytes.size());
  if (m_received != m_size)
  {
    return;
  }

  m_state = OtaState::VERIFYING;
  const auto digest = m_target.finish();
  if (!digest)
  {
    fail(OtaFailure::FINISH);
    return;
  }
  if (*digest != m_sha256)
  {
    fail(OtaFailure::HASH);
    return;
  }

  m_state = OtaState::ACTIVATING;
  if (!m_target.activate())
  {
    fail(OtaFailure::FINISH);
    return;
  }
  m_rebootRequested = true;
}

void OtaSession::service()
{
  if (m_abortPending)
  {
    m_target.abort();
    m_abortPending = false;
    m_opened = false;
  }
  if (m_markValidPending)
  {
    m_markValidPending = false;
    m_confirmed = m_target.markValid();
  }
}

bool OtaSession::accepting() const
{
  return m_state == OtaState::RECEIVING;
}

bool OtaSession::rebootRequested() const
{
  return m_rebootRequested;
}

OtaSnapshot_t OtaSession::snapshot() const
{
  return {.state = m_state,
          .bytesReceived = m_received,
          .confirmed = m_confirmed,
          .bootedPendingVerify = m_bootedPendingVerify,
          .lastFailure = m_lastFailure};
}

void OtaSession::fail(OtaFailure failure)
{
  m_state = OtaState::FAILED;
  m_lastFailure = failure;
  if (m_opened)
  {
    m_abortPending = true;
  }
}

} // namespace core
