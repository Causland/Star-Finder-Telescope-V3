/// @file
/// ControlRunner hands intents to the control loop in order and holds one the loop cannot take.

#include "core/axis_id.hpp"
#include "core/control/control_loop.hpp"
#include "core/link_state.hpp"
#include "fakes/fake_digital_input.hpp"
#include "fakes/fake_imu_sensor.hpp"
#include "fakes/fake_pulse_capture.hpp"
#include "fakes/fake_pwm_output.hpp"
#include "feedback_360_sample.hpp"
#include "imu_sample.hpp"
#include "runtime/control_runner.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <optional>
#include <vector>

using core::AZ;
using core::EL;
using core::FOCUS;

namespace
{

constexpr core::AxisConfig_t AXIS_CONFIG{
    .feedback = {.dutyMin = test::FEEDBACK_DUTY_MIN,
                 .dutyMax = test::FEEDBACK_DUTY_MAX,
                 .periodMinUs = 1000,
                 .periodMaxUs = 1200,
                 .staleTimeoutUs = 20'000,
                 .maxShaftSpeedDps = 900.0},
    .pid = {.kP = 0.05, .integralLimit = 0.2},
    .output = {.centerUs = 1500,
               .deadbandUs = 30,
               .maxOffsetUs = 220,
               .minSpeedDps = 45.0,
               .maxSpeedDps = 710.0},
    .gearRatio = 1.0,
    .reversed = false,
};

constexpr core::ShaperConfig_t SHAPER_CONFIG{.settleToleranceDeg = 1.0};

constexpr core::ControlLoopConfig_t CONFIG{
    .supervisor = {.horizonLimitDeg = 10.0,
                   .horizonHysteresisDeg = 2.0,
                   .caps = {{{.maxRateDps = 20.0, .maxAccelDps2 = 40.0},
                             {.maxRateDps = 20.0, .maxAccelDps2 = 40.0},
                             {.maxRateDps = 20.0, .maxAccelDps2 = 40.0}}},
                   .imuImplausibleTimeoutUs = 500'000,
                   .settleTimeoutUs = 2'000'000},
    .imu = {.gravityToleranceG = 0.1, .filterTimeConstantUs = 100'000, .staleTimeoutUs = 200'000},
    .axes = {AXIS_CONFIG, AXIS_CONFIG, AXIS_CONFIG},
    .shapers = {SHAPER_CONFIG, SHAPER_CONFIG, SHAPER_CONFIG},
};

/// Inputs from outside the tick: link up.
constexpr core::TickInputs_t INPUTS{.link = core::LinkState::CONNECTED, .otaFailed = false};

/// A control loop over fakes, with a runner on top.
class ControlRunnerTest : public ::testing::Test
{
protected:
  /// Run one tick, feeding intents with the given tags from `m_pending`.
  ///
  /// @return the result tags of the tick.
  std::vector<uint32_t> tick()
  {
    m_imu.setSample(test::imuSampleAt(45.0, m_nowUs));
    const auto results{m_runner.tick(m_nowUs, INPUTS,
                                     [this]() -> std::optional<core::Intent_t>
                                     {
                                       ++m_nextCalls;
                                       if (m_pending.empty())
                                       {
                                         return std::nullopt;
                                       }
                                       const uint32_t tag{m_pending.front()};
                                       m_pending.erase(m_pending.begin());
                                       return core::Intent_t{.tag = tag,
                                                             .body = core::StopManualIntent_t{}};
                                     })};
    m_nowUs += 10'000;
    std::vector<uint32_t> tags;
    std::ranges::transform(results, std::back_inserter(tags), &core::IntentResult_t::tag);
    return tags;
  }

  std::array<test::FakePulseCapture, core::AXIS_COUNT> m_captures; ///< Per-axis feedback.
  std::array<test::FakePwmOutput, core::AXIS_COUNT> m_pwms;        ///< Per-axis output.
  test::FakeDigitalInput m_elLow;                                  ///< El low switch.
  test::FakeDigitalInput m_elHigh;                                 ///< El high switch.
  test::FakeDigitalInput m_focusLow;                               ///< Focus low switch.
  test::FakeDigitalInput m_focusHigh;                              ///< Focus high switch.
  test::FakeImuSensor m_imu;                                       ///< Tube IMU.
  core::ControlLoop m_loop{CONFIG,
                           {.az = {.capture = m_captures.at(AZ), .pwm = m_pwms.at(AZ)},
                            .el = {.capture = m_captures.at(EL), .pwm = m_pwms.at(EL)},
                            .focus = {.capture = m_captures.at(FOCUS), .pwm = m_pwms.at(FOCUS)},
                            .elLow = m_elLow,
                            .elHigh = m_elHigh,
                            .focusLow = m_focusLow,
                            .focusHigh = m_focusHigh,
                            .imu = m_imu}}; ///< The control loop under test.
  runtime::ControlRunner m_runner{m_loop};  ///< The runner under test.
  std::vector<uint32_t> m_pending;          ///< Tags `next` yields, in order.
  std::size_t m_nextCalls{};                ///< Times `next` was called.
  uint64_t m_nowUs{1'000'000};              ///< Time of the next tick, in µs.
};

} // namespace

TEST_F(ControlRunnerTest, IntentsReachTheTickInOrder)
{
  m_pending = {1, 2};
  EXPECT_EQ(tick(), (std::vector<uint32_t>{1, 2}));
}

TEST_F(ControlRunnerTest, IntentThatDoesNotFitWaitsForNextTick)
{
  for (uint32_t tag{1}; tag <= core::INTENT_QUEUE_CAPACITY + 1; ++tag)
  {
    m_pending.push_back(tag);
  }
  const auto first{tick()};
  ASSERT_EQ(first.size(), core::INTENT_QUEUE_CAPACITY);
  EXPECT_EQ(first.back(), core::INTENT_QUEUE_CAPACITY);
  // The ninth intent was pulled and is held; `next` is not asked for another.
  EXPECT_EQ(m_nextCalls, core::INTENT_QUEUE_CAPACITY + 1);
  const auto second{tick()};
  ASSERT_FALSE(second.empty());
  EXPECT_EQ(second.front(), core::INTENT_QUEUE_CAPACITY + 1);
}

TEST_F(ControlRunnerTest, LocalTagsAreNotNetworkTags)
{
  EXPECT_TRUE(runtime::isNetworkTag(1));
  EXPECT_FALSE(runtime::isNetworkTag(runtime::LOCAL_TAG_BASE));
  EXPECT_FALSE(runtime::isNetworkTag(runtime::LOCAL_TAG_BASE + 5));
}
