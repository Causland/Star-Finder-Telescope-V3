/// @file
/// Tests for the simulator's scenario runner: timed events and command lines from a pipe.

#include "core/axis_id.hpp"
#include "sim/clock.hpp"
#include "sim/gps_stream.hpp"
#include "sim/log_ring.hpp"
#include "sim/mount.hpp"
#include "sim/scenario.hpp"
#include "sim/scenario_runner.hpp"
#include "sim/sim_command.hpp"
#include "sim/sky.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <unistd.h>

#include <array>
#include <chrono>
#include <cstdio>
#include <functional>
#include <span>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace
{

using ::testing::HasSubstr;

/// Poll a condition until it holds or 2 s pass.
///
/// @param[in] condition the condition.
/// @return whether it held in time.
bool eventually(const std::function<bool()>& condition)
{
  const auto deadline{std::chrono::steady_clock::now() + std::chrono::seconds{2}};
  while (std::chrono::steady_clock::now() < deadline)
  {
    if (condition())
    {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds{5});
  }
  return condition();
}

/// @param[in] file a temporary file written by the runner.
/// @return everything in it.
std::string contents(std::FILE* file)
{
  (void)std::fflush(file);
  (void)std::fseek(file, 0, SEEK_SET);
  std::string text;
  std::array<char, 256> buffer{};
  while (std::fgets(buffer.data(), static_cast<int>(buffer.size()), file) != nullptr)
  {
    text += buffer.data();
  }
  return text;
}

/// A runner on a pipe, with its output and errors in temporary files.
class ScenarioRunnerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    ASSERT_EQ(pipe(m_pipe.data()), 0);
    m_out = std::tmpfile();
    m_errors = std::tmpfile();
    ASSERT_NE(m_out, nullptr);
    ASSERT_NE(m_errors, nullptr);
  }

  void TearDown() override
  {
    closeInput();
    (void)close(m_pipe.at(0));
    (void)std::fclose(m_out);
    (void)std::fclose(m_errors);
  }

  /// Write text to the runner's input.
  ///
  /// @param[in] text the text.
  void send(std::string_view text) const
  {
    ASSERT_EQ(write(m_pipe.at(1), text.data(), text.size()), static_cast<ssize_t>(text.size()));
  }

  /// Close the runner's input: end of input.
  void closeInput()
  {
    if (m_pipe.at(1) >= 0)
    {
      (void)close(m_pipe.at(1));
      m_pipe.at(1) = -1;
    }
  }

  /// @return the read end of the pipe.
  [[nodiscard]] int input() const { return m_pipe.at(0); }

  const sim::Clock m_clock;                                             ///< Telescope time.
  sim::Mount m_mount{sim::MountParams_t{}};                             ///< The mount.
  sim::SimGpsStream m_gps{m_clock, sim::GpsParams_t{.timeToFixUs = 0}}; ///< The receiver.
  std::FILE* m_out{};                                                   ///< The runner's log.
  std::FILE* m_errors{};                                                ///< The runner's errors.

private:
  std::array<int, 2> m_pipe{-1, -1}; ///< Read and write ends.
};

TEST_F(ScenarioRunnerTest, AlsoSendsItsLinesToTheLogRing)
{
  sim::LogRing ring;
  sim::ScenarioRunner runner{m_clock, m_mount, m_gps, {}, input(), m_out, m_errors, &ring};
  runner.start();

  send("gps_fix off\nnonsense\n");

  std::array<core::LogLine_t, 4> lines{};
  std::size_t count{};
  ASSERT_TRUE(eventually(
      [&]
      {
        count += ring.drain(std::span{lines}.subspan(count));
        return count >= 2;
      }));
  runner.stop();
  const std::string first{lines.at(0).text.data(), lines.at(0).length};
  const std::string second{lines.at(1).text.data(), lines.at(1).length};
  EXPECT_THAT(first, HasSubstr(") sim: event "));
  EXPECT_EQ(first.front(), 'I');
  EXPECT_THAT(second, HasSubstr(") sim: bad command line: "));
  EXPECT_EQ(second.front(), 'W');
}

TEST_F(ScenarioRunnerTest, AppliesCommandLinesAndLogsThem)
{
  sim::ScenarioRunner runner{m_clock, m_mount, m_gps, {}, input(), m_out, m_errors};
  runner.start();

  send("feedback_lost az on\n  \nswitch_stuck focus high pressed\ngps_");
  send("fix off\n");

  EXPECT_TRUE(eventually([this] { return !m_gps.hasFix(); }));
  runner.stop();
  const sim::MountTruth_t truth{m_mount.truth(m_clock.nowUs())};
  EXPECT_TRUE(truth.axes.at(core::AZ).feedbackLost);
  EXPECT_TRUE(truth.axes.at(core::FOCUS).highSwitch);
  EXPECT_EQ(contents(m_out), "event: feedback_lost az on\n"
                             "event: switch_stuck focus high pressed\n"
                             "event: gps_fix off\n");
  EXPECT_EQ(contents(m_errors), "");
}

TEST_F(ScenarioRunnerTest, ReportsBadLinesAndCarriesOn)
{
  sim::ScenarioRunner runner{m_clock, m_mount, m_gps, {}, input(), m_out, m_errors};
  runner.start();

  send("feedback_lost tilt on\ngps_fix off\n");

  EXPECT_TRUE(eventually([this] { return !m_gps.hasFix(); }));
  runner.stop();
  EXPECT_THAT(contents(m_errors), HasSubstr("error: feedback_lost: not an axis: tilt\n"));
  EXPECT_EQ(contents(m_out), "event: gps_fix off\n");
}

TEST_F(ScenarioRunnerTest, AppliesEventsAtTheirTimeAndAfterTheInputEnds)
{
  const std::vector<sim::ScenarioEvent_t> events{
      {.atUs = m_clock.nowUs() + 200'000,
       .command = sim::FeedbackLostCommand_t{.axis = core::AxisId::EL, .lost = true}}};
  sim::ScenarioRunner runner{m_clock, m_mount, m_gps, events, input(), m_out, m_errors};
  runner.start();

  // A last line without its line end still counts at the end of input.
  send("gps_fix off");
  closeInput();
  EXPECT_TRUE(eventually([this] { return !m_gps.hasFix(); }));
  EXPECT_FALSE(m_mount.truth(m_clock.nowUs()).axes.at(core::EL).feedbackLost);

  EXPECT_TRUE(
      eventually([this] { return m_mount.truth(m_clock.nowUs()).axes.at(core::EL).feedbackLost; }));
  EXPECT_GE(m_clock.nowUs(), events.front().atUs);
  runner.stop();
  EXPECT_EQ(contents(m_out), "event: gps_fix off\nevent: feedback_lost el on\n");
}

TEST_F(ScenarioRunnerTest, TakesTheSkyWithoutLoggingIt)
{
  sim::Sky sky;
  sim::ScenarioRunner runner{m_clock, m_mount, m_gps, {}, input(), m_out, m_errors, nullptr, &sky};
  EXPECT_FALSE(sky.targets().has_value());
  runner.start();

  send("sky 10 20 0.5 200\n");

  EXPECT_TRUE(eventually([&] { return sky.targets().has_value(); }));
  runner.stop();
  const auto targets{sky.targets()};
  if (!targets || targets->size() != 1)
  {
    FAIL() << "not one target";
  }
  EXPECT_EQ(targets->front().elDeg, 20.0);
  EXPECT_EQ(contents(m_out), "");
}

} // namespace
