/// @file
/// Tests for runtime::CameraRunner.

#include "fakes/fake_camera_link.hpp"
#include "fakes/fake_camera_sensor.hpp"
#include "runtime/camera_runner.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <future>
#include <latch>
#include <optional>
#include <span>
#include <thread>

namespace
{

using core::CameraState;
using namespace std::chrono_literals;

/// Upper bound on any wait in these tests; reaching it is a failure, not a pass.
constexpr auto FAILURE_BOUND{5s};

/// A short wait during which a call that must wait has to stay unfinished.
constexpr auto STILL_WAITING{50ms};

/// A sensor whose first `read` blocks until the test releases it.
class BlockingSensor final : public core::CameraSensor
{
public:
  [[nodiscard]] bool configure(const core::CameraSettings_t& settings) override
  {
    return fake.configure(settings);
  }
  [[nodiscard]] core::CameraLimits_t limits() const override { return fake.limits(); }
  [[nodiscard]] bool startCapture(core::Resolution resolution) override
  {
    return fake.startCapture(resolution);
  }
  [[nodiscard]] std::optional<std::size_t> frameSize() override { return fake.frameSize(); }
  [[nodiscard]] std::size_t read(std::span<std::byte> out) override
  {
    if (!m_blocked.exchange(true))
    {
      entered.count_down();
      m_release.wait();
    }
    return fake.read(out);
  }
  [[nodiscard]] std::size_t fifoLimitBytes() const override { return fake.fifoLimitBytes(); }

  /// Let the first `read` return; later calls do nothing.
  void release()
  {
    if (!m_released.exchange(true))
    {
      m_release.count_down();
    }
  }

  test::FakeCameraSensor fake; ///< Does the work.
  std::latch entered{1};       ///< Counted down when the first `read` starts.

private:
  std::latch m_release{1};             ///< The first `read` returns once this is counted down.
  std::atomic<bool> m_released{false}; ///< `release` has counted `m_release` down.
  std::atomic<bool> m_blocked{false};  ///< The first `read` has started.
};

/// A runner whose steps run on their own thread, as on the camera task.
class CameraRunnerTest : public testing::Test
{
protected:
  void TearDown() override
  {
    sensor.release();
    m_stop = true;
    if (m_thread.joinable())
    {
      m_thread.join();
    }
  }

  /// Step the runner on another thread until stopped; one step blocks in the sensor's first
  /// `read`.
  void stepOnThread()
  {
    m_thread = std::thread{[this]
                           {
                             uint64_t nowUs{0};
                             while (!m_stop)
                             {
                               runner.step(nowUs, false, m_link);
                               nowUs += 10'000;
                             }
                           }};
  }

  BlockingSensor sensor;
  runtime::CameraRunner runner{sensor};

private:
  test::FakeCameraLink m_link;     ///< Used only by the stepping thread.
  std::atomic<bool> m_stop{false}; ///< Tells the stepping thread to exit.
  std::thread m_thread;            ///< Steps the runner.
};

TEST_F(CameraRunnerTest, SnapshotDoesNotWaitForAStep)
{
  ASSERT_TRUE(runner.liveView(true, 5.0F).has_value());
  stepOnThread();
  sensor.entered.wait(); // a step is now inside the sensor, holding the service

  auto snapshot{std::async(std::launch::async, [this] { return runner.snapshot(); })};
  const std::future_status status{snapshot.wait_for(FAILURE_BOUND)};
  sensor.release(); // before `snapshot` is destroyed, which waits for the call to return
  ASSERT_EQ(status, std::future_status::ready);
  EXPECT_EQ(snapshot.get().state, CameraState::LIVE_VIEW);
}

TEST_F(CameraRunnerTest, CapturePortDoesNotWaitForAStep)
{
  runner.setCapturePort(8006);
  ASSERT_TRUE(runner.liveView(true, 5.0F).has_value());
  stepOnThread();
  sensor.entered.wait();

  auto port{std::async(std::launch::async, [this] { return runner.capturePort(); })};
  const std::future_status status{port.wait_for(FAILURE_BOUND)};
  sensor.release(); // before `port` is destroyed, which waits for the call to return
  ASSERT_EQ(status, std::future_status::ready);
  EXPECT_EQ(port.get(), 8006);
}

TEST_F(CameraRunnerTest, ControlCallWaitsAtMostOneStep)
{
  ASSERT_TRUE(runner.liveView(true, 5.0F).has_value());
  stepOnThread();
  sensor.entered.wait();

  auto liveView{std::async(std::launch::async, [this] { return runner.liveView(false, 0.0F); })};
  EXPECT_EQ(liveView.wait_for(STILL_WAITING), std::future_status::timeout);
  sensor.release(); // the step finishes
  ASSERT_EQ(liveView.wait_for(FAILURE_BOUND), std::future_status::ready);
  EXPECT_TRUE(liveView.get().has_value());
}

TEST(CameraRunner, SnapshotTracksService)
{
  test::FakeCameraSensor sensor;
  test::FakeCameraLink link;
  runtime::CameraRunner runner{sensor};
  EXPECT_EQ(runner.snapshot().state, CameraState::IDLE);

  ASSERT_TRUE(runner.liveView(true, 5.0F).has_value());
  EXPECT_EQ(runner.snapshot().state, CameraState::LIVE_VIEW);

  runner.step(0, false, link); // starts and sends one 2000-byte VGA frame
  EXPECT_EQ(runner.snapshot().framesSent, 1U);

  core::CameraSettings_t applied{};
  core::CameraLimits_t limits{};
  ASSERT_TRUE(
      runner
          .configure(
              core::CameraSettings_t{.autoExposure = false, .exposureUs = 1000, .gain = 2.0F},
              applied, limits)
          .has_value());
  ASSERT_TRUE(runner.liveView(false, 0.0F).has_value());
  runner.step(10'000, false, link); // idle: applies the settings
  const core::CameraSnapshot_t snapshot{runner.snapshot()};
  EXPECT_EQ(snapshot.state, CameraState::IDLE);
  EXPECT_FALSE(snapshot.settings.autoExposure);
  EXPECT_EQ(snapshot.settings.exposureUs, 1000U);

  const auto captureId{runner.capture(20'000)};
  ASSERT_TRUE(captureId.has_value());
  EXPECT_EQ(runner.snapshot().state, CameraState::CAPTURING);
}

TEST(CameraRunner, CapturePortIsForwarded)
{
  test::FakeCameraSensor sensor;
  runtime::CameraRunner runner{sensor};
  runner.setCapturePort(8006);
  EXPECT_EQ(runner.capturePort(), 8006);
}

} // namespace
