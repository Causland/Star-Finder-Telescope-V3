/// @file
/// Tests for core::OtaSession.

#include "core/ota/ota_session.hpp"
#include "fakes/fake_firmware_update_target.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <array>
#include <cstddef>

namespace
{

using core::LinkState;
using core::OtaFailure;
using core::OtaSession;
using core::OtaState;
using core::RejectReason;
using core::Sha256Digest;
using testing::ElementsAre;
using testing::IsEmpty;

constexpr Sha256Digest HASH{1, 2, 3, 4, 5, 6, 7, 8};
constexpr Sha256Digest OTHER_HASH{9, 9, 9};

std::array<std::byte, 16> bytes()
{
  return {};
}

class OtaSessionTest : public testing::Test
{
protected:
  /// Accept an update of `size` bytes and open the slot.
  ///
  /// @param[in] size the image's size, in bytes.
  void startAndConnect(uint32_t size)
  {
    ASSERT_TRUE(session.start(0, size, HASH).has_value());
    ASSERT_TRUE(session.connected(0));
  }

  /// Feed `n` bytes.
  ///
  /// @param[in] nowUs telescope clock, in µs.
  /// @param[in] n the number of bytes.
  void feed(uint64_t nowUs, size_t n)
  {
    const auto b = bytes();
    session.data(nowUs, std::span<const std::byte>{b}.first(n));
  }

  test::FakeFirmwareUpdateTarget target;
  OtaSession session{target};
};

TEST_F(OtaSessionTest, HappyPathCallsTargetInOrderAndRequestsReboot)
{
  target.finishHash = HASH;
  startAndConnect(10);
  feed(1, 4);
  EXPECT_TRUE(session.accepting());
  feed(2, 6);

  EXPECT_THAT(target.calls, ElementsAre("begin", "write", "write", "finish", "activate"));
  EXPECT_EQ(target.written.size(), 10U);
  EXPECT_TRUE(session.rebootRequested());
  EXPECT_FALSE(session.accepting());
  EXPECT_EQ(session.snapshot().bytesReceived, 10U);
}

TEST_F(OtaSessionTest, StartNeverCallsTarget)
{
  ASSERT_TRUE(session.start(0, 10, HASH).has_value());
  EXPECT_THAT(target.calls, IsEmpty());
}

TEST_F(OtaSessionTest, StepNeverCallsTarget)
{
  target.pending = true;
  OtaSession pendingSession{target};
  EXPECT_FALSE(pendingSession.step(0, LinkState::CONNECTED));
  EXPECT_THAT(target.calls, IsEmpty());
}

TEST_F(OtaSessionTest, StartRefusedWhenNotIdle)
{
  ASSERT_TRUE(session.start(0, 10, HASH).has_value());
  const auto second = session.start(1, 10, HASH);
  ASSERT_FALSE(second.has_value());
  EXPECT_EQ(second.error(), RejectReason::OTA_FAILED);
  EXPECT_EQ(session.snapshot().state, OtaState::RECEIVING);
}

TEST_F(OtaSessionTest, StartRefusedWhenOversize)
{
  const auto result = session.start(0, target.slotSize + 1, HASH);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error(), RejectReason::OTA_FAILED);
  EXPECT_TRUE(session.step(1, LinkState::CONNECTED));
  EXPECT_FALSE(session.step(2, LinkState::CONNECTED));
  EXPECT_EQ(session.snapshot().lastFailure, OtaFailure::BEGIN);
}

TEST_F(OtaSessionTest, StartRefusedWhenZeroSize)
{
  const auto result = session.start(0, 0, HASH);
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error(), RejectReason::OTA_FAILED);
  EXPECT_TRUE(session.step(1, LinkState::CONNECTED));
  EXPECT_FALSE(session.step(2, LinkState::CONNECTED));
}

TEST_F(OtaSessionTest, BeginFailureFails)
{
  target.beginOk = false;
  ASSERT_TRUE(session.start(0, 10, HASH).has_value());
  EXPECT_FALSE(session.connected(0));
  EXPECT_EQ(session.snapshot().lastFailure, OtaFailure::BEGIN);
  EXPECT_TRUE(session.step(1, LinkState::CONNECTED));
  session.service();
  EXPECT_THAT(target.calls, ElementsAre("begin")); // nothing was opened, so nothing to abort
}

TEST_F(OtaSessionTest, TooManyBytesFails)
{
  startAndConnect(4);
  feed(1, 5);
  EXPECT_EQ(session.snapshot().lastFailure, OtaFailure::TOO_LONG);
  EXPECT_TRUE(session.step(2, LinkState::CONNECTED));
  session.service();
  EXPECT_THAT(target.calls, ElementsAre("begin", "abort"));
}

TEST_F(OtaSessionTest, WriteErrorFails)
{
  target.writeOk = false;
  startAndConnect(10);
  feed(1, 4);
  EXPECT_EQ(session.snapshot().lastFailure, OtaFailure::WRITE);
  EXPECT_TRUE(session.step(2, LinkState::CONNECTED));
  session.service();
  EXPECT_THAT(target.calls, ElementsAre("begin", "write", "abort"));
}

TEST_F(OtaSessionTest, FinishErrorFails)
{
  target.finishHash = std::nullopt;
  startAndConnect(4);
  feed(1, 4);
  EXPECT_EQ(session.snapshot().lastFailure, OtaFailure::FINISH);
  EXPECT_FALSE(session.rebootRequested());
  session.service();
  EXPECT_THAT(target.calls, ElementsAre("begin", "write", "finish", "abort"));
}

TEST_F(OtaSessionTest, ActivateErrorFails)
{
  target.finishHash = HASH;
  target.activateOk = false;
  startAndConnect(4);
  feed(1, 4);
  EXPECT_EQ(session.snapshot().lastFailure, OtaFailure::FINISH);
  EXPECT_FALSE(session.rebootRequested());
  session.service();
  EXPECT_THAT(target.calls, ElementsAre("begin", "write", "finish", "activate", "abort"));
}

TEST_F(OtaSessionTest, HashMismatchFails)
{
  target.finishHash = OTHER_HASH;
  startAndConnect(4);
  feed(1, 4);
  EXPECT_EQ(session.snapshot().lastFailure, OtaFailure::HASH);
  EXPECT_FALSE(session.rebootRequested());
  EXPECT_TRUE(session.step(2, LinkState::CONNECTED));
  session.service();
  EXPECT_THAT(target.calls, ElementsAre("begin", "write", "finish", "abort"));
}

TEST_F(OtaSessionTest, InactivityTimesOut)
{
  startAndConnect(10);
  feed(0, 4);
  EXPECT_FALSE(session.step(core::OTA_INACTIVITY_TIMEOUT_US, LinkState::CONNECTED));
  EXPECT_TRUE(session.step(core::OTA_INACTIVITY_TIMEOUT_US + 1, LinkState::CONNECTED));
  EXPECT_EQ(session.snapshot().lastFailure, OtaFailure::TIMEOUT);
}

TEST_F(OtaSessionTest, StepWithEarlierTimeThanLastDataDoesNotTimeOut)
{
  startAndConnect(10);
  feed(10, 4);
  EXPECT_FALSE(session.step(5, LinkState::CONNECTED));
  EXPECT_EQ(session.snapshot().state, OtaState::RECEIVING);
}

TEST_F(OtaSessionTest, LinkLossFails)
{
  startAndConnect(10);
  EXPECT_TRUE(session.step(1, LinkState::DISCONNECTED));
  EXPECT_EQ(session.snapshot().lastFailure, OtaFailure::LINK);
}

TEST_F(OtaSessionTest, SilentLinkFails)
{
  // The supervisor leaves Updating on any link state but connected; so must the session.
  startAndConnect(10);
  EXPECT_TRUE(session.step(1, LinkState::SILENT));
  EXPECT_EQ(session.snapshot().lastFailure, OtaFailure::LINK);
  EXPECT_EQ(session.snapshot().state, OtaState::IDLE);
}

TEST_F(OtaSessionTest, SecondConnectionFailsWithoutReopeningTheSlot)
{
  // The first client hung up mid-image; a second one must not restart the slot.
  startAndConnect(10);
  feed(1, 4);
  EXPECT_FALSE(session.connected(2));
  EXPECT_FALSE(session.accepting());
  EXPECT_THAT(target.calls, ElementsAre("begin", "write"));
  EXPECT_TRUE(session.step(3, LinkState::CONNECTED));
  EXPECT_EQ(session.snapshot().lastFailure, OtaFailure::LINK);
  session.service();
  EXPECT_THAT(target.calls, ElementsAre("begin", "write", "abort"));
}

TEST_F(OtaSessionTest, RetryAfterFailureStartsClean)
{
  target.finishHash = OTHER_HASH;
  startAndConnect(4);
  feed(1, 4);
  EXPECT_TRUE(session.step(2, LinkState::CONNECTED));
  EXPECT_EQ(session.snapshot().state, OtaState::IDLE);
  EXPECT_EQ(session.snapshot().lastFailure, OtaFailure::HASH);
  session.service();

  EXPECT_TRUE(session.start(3, 10, HASH).has_value());
  EXPECT_EQ(session.snapshot().lastFailure, OtaFailure::NONE);
  EXPECT_EQ(session.snapshot().bytesReceived, 0U);
}

TEST_F(OtaSessionTest, StartRefusedWhileAbortPending)
{
  target.finishHash = OTHER_HASH;
  startAndConnect(4);
  feed(1, 4);
  EXPECT_TRUE(session.step(2, LinkState::CONNECTED));

  EXPECT_FALSE(session.start(3, 10, HASH).has_value());
  session.service();
  EXPECT_TRUE(session.step(4, LinkState::CONNECTED));
  EXPECT_TRUE(session.start(5, 10, HASH).has_value());
}

TEST_F(OtaSessionTest, ConfirmsOnceAfterPendingBoot)
{
  target.pending = true;
  OtaSession pendingSession{target};
  EXPECT_FALSE(pendingSession.snapshot().confirmed);

  EXPECT_FALSE(pendingSession.step(0, LinkState::CONNECTED));
  EXPECT_FALSE(pendingSession.step(1, LinkState::CONNECTED));
  pendingSession.service();
  EXPECT_FALSE(pendingSession.step(2, LinkState::CONNECTED));
  pendingSession.service();

  EXPECT_THAT(target.calls, ElementsAre("markValid"));
  EXPECT_TRUE(pendingSession.snapshot().confirmed);
  // Still reported after confirmation: the ground station tells a booted update from a
  // rollback by it.
  EXPECT_TRUE(pendingSession.snapshot().bootedPendingVerify);
}

TEST_F(OtaSessionTest, FailedConfirmationIsRetried)
{
  target.pending = true;
  target.markValidOk = false;
  OtaSession pendingSession{target};

  EXPECT_FALSE(pendingSession.step(0, LinkState::CONNECTED));
  pendingSession.service();
  EXPECT_FALSE(pendingSession.snapshot().confirmed);

  // Not retried while the same connection lasts, so a lasting failure does not spin.
  target.markValidOk = true;
  EXPECT_FALSE(pendingSession.step(1, LinkState::CONNECTED));
  pendingSession.service();
  EXPECT_FALSE(pendingSession.snapshot().confirmed);

  // The next connect retries.
  EXPECT_FALSE(pendingSession.step(2, LinkState::DISCONNECTED));
  EXPECT_FALSE(pendingSession.step(3, LinkState::CONNECTED));
  pendingSession.service();
  EXPECT_TRUE(pendingSession.snapshot().confirmed);
  EXPECT_THAT(target.calls, ElementsAre("markValid", "markValid"));
}

TEST_F(OtaSessionTest, NotPendingIsConfirmedAtBoot)
{
  EXPECT_TRUE(session.snapshot().confirmed);
  EXPECT_FALSE(session.snapshot().bootedPendingVerify);
  EXPECT_FALSE(session.step(0, LinkState::CONNECTED));
  session.service();
  EXPECT_THAT(target.calls, IsEmpty());
}

} // namespace
