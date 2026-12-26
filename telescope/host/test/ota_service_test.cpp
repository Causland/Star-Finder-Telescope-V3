/// @file
/// Tests for runtime::OtaService.

#include "fakes/fake_firmware_update_target.hpp"
#include "runtime/ota_service.hpp"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <future>
#include <latch>
#include <string_view>
#include <thread>

namespace
{

using core::LinkState;
using core::OtaFailure;
using core::OtaState;
using core::Sha256Digest;
using namespace std::chrono_literals;

constexpr Sha256Digest HASH{1, 2, 3, 4, 5, 6, 7, 8};

/// Longest a call that must not wait behind the target may take.
constexpr auto PROMPT{50ms};

/// A service whose target blocks a chosen call until the test releases it.
class OtaServiceTest : public testing::Test
{
protected:
  /// Make the target's `call` block until `release()`; `waitBlocked()` returns once it does.
  ///
  /// @param[in] call the call's name, as `onCall` gets it.
  void blockOn(std::string_view call)
  {
    target.onCall = [this, call](std::string_view name)
    {
      if (name == call)
      {
        m_entered.count_down();
        m_release.wait();
      }
    };
  }

  /// Wait until the OTA thread is inside the blocked target call.
  void waitBlocked() { m_entered.wait(); }

  /// Let the blocked target call return.
  void release() { m_release.count_down(); }

  /// Call `tick` on another thread.
  /// @return its result, or none if it did not return within `PROMPT`.
  [[nodiscard]] std::optional<bool> promptTick()
  {
    auto result{
        std::async(std::launch::async, [this] { return service.tick(0, LinkState::CONNECTED); })};
    if (result.wait_for(PROMPT) != std::future_status::ready)
    {
      // Unblock the target so the stuck tick can finish before the test ends.
      release();
      return std::nullopt;
    }
    return result.get();
  }

  /// Call `start` for a 100-byte update on another thread.
  /// @return its result, or none if it did not return within `PROMPT`.
  [[nodiscard]] std::optional<core::RequestResult> promptStart()
  {
    auto result{std::async(std::launch::async, [this] { return service.start(0, 100, HASH); })};
    if (result.wait_for(PROMPT) != std::future_status::ready)
    {
      release();
      return std::nullopt;
    }
    return result.get();
  }

  /// Call `snapshot` on another thread.
  /// @return true if it returned within `PROMPT`.
  [[nodiscard]] bool promptSnapshot()
  {
    auto result{std::async(std::launch::async, [this] { return service.snapshot(); })};
    if (result.wait_for(PROMPT) != std::future_status::ready)
    {
      release();
      return false;
    }
    return true;
  }

  test::FakeFirmwareUpdateTarget target;
  runtime::OtaService service{target};

private:
  std::latch m_entered{1}; ///< Counted down when the blocked call starts.
  std::latch m_release{1}; ///< Counted down to let the blocked call return.
};

TEST_F(OtaServiceTest, TickDoesNotBlockWhileTargetWrites)
{
  ASSERT_TRUE(service.start(0, 100, HASH).has_value());
  ASSERT_TRUE(service.connected(0));
  blockOn("write");
  std::array<std::byte, 10> chunk{};
  std::thread ota{[&] { service.data(0, chunk); }};
  waitBlocked();

  EXPECT_EQ(promptTick(), std::optional<bool>{false});
  EXPECT_TRUE(promptSnapshot());

  release();
  ota.join();
  EXPECT_EQ(service.snapshot().bytesReceived, 10U);
}

TEST_F(OtaServiceTest, ContendedTickStillRunsStepLater)
{
  ASSERT_TRUE(service.start(0, 100, HASH).has_value());
  ASSERT_TRUE(service.connected(0));
  blockOn("write");
  std::array<std::byte, 10> chunk{};
  std::thread ota{[&] { service.data(0, chunk); }};
  waitBlocked();
  ASSERT_EQ(promptTick(), std::optional<bool>{false});
  release();
  ota.join();

  // The link drop the contended tick could not see is reported by the next one.
  EXPECT_TRUE(service.tick(1, LinkState::DISCONNECTED));
  EXPECT_EQ(service.snapshot().lastFailure, OtaFailure::LINK);
}

TEST_F(OtaServiceTest, FailureFromOtaTaskIsReportedOnce)
{
  ASSERT_TRUE(service.start(0, 100, HASH).has_value());
  ASSERT_TRUE(service.connected(0));
  target.writeOk = false;
  std::array<std::byte, 10> chunk{};
  service.data(0, chunk);
  EXPECT_FALSE(service.accepting());

  EXPECT_TRUE(service.tick(0, LinkState::CONNECTED));
  EXPECT_FALSE(service.tick(0, LinkState::CONNECTED));
  EXPECT_EQ(service.snapshot().state, OtaState::IDLE);
  EXPECT_EQ(service.snapshot().lastFailure, OtaFailure::WRITE);
}

TEST_F(OtaServiceTest, FailureIsReportedOnceWhenTheTickIsContended)
{
  ASSERT_TRUE(service.start(0, 100, HASH).has_value());
  ASSERT_TRUE(service.connected(0));
  target.writeOk = false;
  std::array<std::byte, 10> chunk{};
  service.data(0, chunk);
  // The deferred abort holds the session while the tick runs.
  blockOn("abort");
  std::thread ota{[&] { service.service(); }};
  waitBlocked();

  EXPECT_EQ(promptTick(), std::optional<bool>{true});
  EXPECT_EQ(promptTick(), std::optional<bool>{false});

  release();
  ota.join();
  EXPECT_FALSE(service.tick(0, LinkState::CONNECTED));
  EXPECT_EQ(service.snapshot().state, OtaState::IDLE);
  // The session is idle again and takes a new update.
  EXPECT_TRUE(service.start(0, 100, HASH).has_value());
}

TEST_F(OtaServiceTest, StartDoesNotBlockWhileServiceRunsFlash)
{
  // A failed update leaves an abort for `service` to run, as an operator retries.
  ASSERT_TRUE(service.start(0, 100, HASH).has_value());
  ASSERT_TRUE(service.connected(0));
  target.writeOk = false;
  std::array<std::byte, 10> chunk{};
  service.data(0, chunk);
  ASSERT_TRUE(service.tick(0, LinkState::CONNECTED));
  blockOn("abort");
  std::thread ota{[&] { service.service(); }};
  waitBlocked();

  EXPECT_EQ(promptStart(),
            std::optional{core::RequestResult{std::unexpected{core::RejectReason::OTA_FAILED}}});

  release();
  ota.join();
  // The supervisor entered Updating before `start`; the next tick makes it leave.
  EXPECT_TRUE(service.tick(0, LinkState::CONNECTED));
  EXPECT_FALSE(service.tick(0, LinkState::CONNECTED));
}

TEST_F(OtaServiceTest, StartRefusedWhileContendedIsReportedByAContendedTick)
{
  ASSERT_TRUE(service.start(0, 100, HASH).has_value());
  ASSERT_TRUE(service.connected(0));
  blockOn("write");
  std::array<std::byte, 10> chunk{};
  std::thread ota{[&] { service.data(0, chunk); }};
  waitBlocked();

  EXPECT_EQ(promptStart(),
            std::optional{core::RequestResult{std::unexpected{core::RejectReason::OTA_FAILED}}});
  EXPECT_EQ(promptTick(), std::optional<bool>{true});
  EXPECT_EQ(promptTick(), std::optional<bool>{false});

  release();
  ota.join();
  EXPECT_FALSE(service.tick(0, LinkState::CONNECTED));
}

TEST_F(OtaServiceTest, StartRefusedByTheSessionAfterAnEarlyReportIsReported)
{
  // A failure the contended tick already reported leaves the session in `FAILED`.
  ASSERT_TRUE(service.start(0, 100, HASH).has_value());
  ASSERT_TRUE(service.connected(0));
  target.writeOk = false;
  std::array<std::byte, 10> chunk{};
  service.data(0, chunk);
  blockOn("abort");
  std::thread ota{[&] { service.service(); }};
  waitBlocked();
  ASSERT_EQ(promptTick(), std::optional<bool>{true});
  release();
  ota.join();

  // A new `BeginUpdate` reaches the uncontended session before the tick returns it to idle.
  EXPECT_FALSE(service.start(0, 100, HASH).has_value());
  // The supervisor entered Updating for it; the next tick must make it leave.
  EXPECT_TRUE(service.tick(0, LinkState::CONNECTED));
  EXPECT_FALSE(service.tick(0, LinkState::CONNECTED));
}

TEST_F(OtaServiceTest, RefusedStartIsReportedOnce)
{
  EXPECT_FALSE(service.start(0, 0, HASH).has_value());
  EXPECT_TRUE(service.tick(0, LinkState::CONNECTED));
  EXPECT_FALSE(service.tick(0, LinkState::CONNECTED));
  EXPECT_EQ(service.snapshot().lastFailure, OtaFailure::BEGIN);
}

TEST_F(OtaServiceTest, VerifiedImageRequestsReboot)
{
  target.finishHash = HASH;
  ASSERT_TRUE(service.start(0, 10, HASH).has_value());
  ASSERT_TRUE(service.connected(0));
  EXPECT_TRUE(service.accepting());
  std::array<std::byte, 10> chunk{};
  service.data(0, chunk);
  EXPECT_TRUE(service.rebootRequested());
  EXPECT_EQ(service.snapshot().state, OtaState::ACTIVATING);
}

TEST_F(OtaServiceTest, ServiceRunsDeferredMarkValid)
{
  target.pending = true;
  runtime::OtaService pendingService{target};
  EXPECT_FALSE(pendingService.snapshot().confirmed);
  EXPECT_FALSE(pendingService.tick(0, LinkState::CONNECTED));
  pendingService.service();
  EXPECT_TRUE(pendingService.snapshot().confirmed);
  EXPECT_EQ(target.calls.back(), "markValid");
}

} // namespace
