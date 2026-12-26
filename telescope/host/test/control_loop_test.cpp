/// @file
/// ControlLoop runs one tick in a fixed order over every hardware fake with a scripted now.

#include "core/axis/axis.hpp"
#include "core/axis_id.hpp"
#include "core/control/control_loop.hpp"
#include "core/link_state.hpp"
#include "core/ota/ota_session.hpp"
#include "core/reject_reason.hpp"
#include "core/setpoint/focus_control.hpp"
#include "core/setpoint/manual_control.hpp"
#include "core/supervisor/safety_supervisor.hpp"
#include "core/trajectory/trajectory_executor.hpp"
#include "fakes/fake_digital_input.hpp"
#include "fakes/fake_imu_sensor.hpp"
#include "fakes/fake_pulse_capture.hpp"
#include "fakes/fake_pwm_output.hpp"
#include "feedback_360_sample.hpp"
#include "imu_sample.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <optional>
#include <span>
#include <tuple>
#include <variant>
#include <vector>

using core::Mode;
using core::RejectReason;

namespace
{

constexpr uint64_t TICK_US{10'000};
using core::AZ;
using core::EL;
using core::FOCUS;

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

/// A trajectory point.
///
/// @param[in] tUs the point's time, in µs.
/// @param[in] azDeg the azimuth angle, in degrees.
/// @param[in] elDeg the elevation angle, in degrees.
///
/// @return the point.
core::TrajectoryPoint_t pt(uint64_t tUs, double azDeg, double elDeg = 0.0)
{
  return {.tUs = tUs, .azDeg = azDeg, .elDeg = elDeg};
}

/// A firmware update gate that records its calls and returns a scripted result.
class FakeGate final : public core::FirmwareUpdateGate
{
public:
  /// One recorded `start` call.
  struct Call_t
  {
    uint64_t nowUs{};            ///< The time passed.
    uint32_t sizeBytes{};        ///< The size passed.
    core::Sha256Digest sha256{}; ///< The digest passed.
  };

  [[nodiscard]] core::RequestResult start(uint64_t nowUs, uint32_t sizeBytes,
                                          const core::Sha256Digest& sha256) override
  {
    m_calls.push_back({.nowUs = nowUs, .sizeBytes = sizeBytes, .sha256 = sha256});
    return m_result;
  }

  /// The recorded calls.
  [[nodiscard]] const std::vector<Call_t>& calls() const { return m_calls; }

  /// Script the result of later calls.
  ///
  /// @param[in] result the result.
  void setResult(const core::RequestResult& result) { m_result = result; }

private:
  std::vector<Call_t> m_calls;    ///< Calls so far.
  core::RequestResult m_result{}; ///< Result to return.
};

/// A control loop over fakes, with an ideal plant: each tick, an axis's feedback reads
/// its previous shaped position, as if the servo followed it exactly.
class ControlLoopTest : public ::testing::Test
{
protected:
  /// Queue an intent; fails the test if the queue is full.
  ///
  /// @param[in] body the intent.
  /// @param[in] tag the tag its result comes back under.
  void submit(const core::IntentBody& body, uint32_t tag = 0)
  {
    ASSERT_TRUE(m_loop.submit({.tag = tag, .body = body}));
  }

  /// Queue a trajectory append.
  ///
  /// @param[in] points the batch; at most `MAX_APPEND_POINTS`.
  /// @param[in] id the trajectory id.
  void append(std::initializer_list<core::TrajectoryPoint_t> points, uint32_t id = 7)
  {
    core::TrajectoryAppendIntent_t intent{.id = id, .points = {}, .count = points.size()};
    std::size_t i{};
    for (const core::TrajectoryPoint_t& point : points)
    {
      intent.points.at(i) = point;
      ++i;
    }
    submit(intent);
  }

  /// Feed each axis's sample and the IMU's, run one tick, and advance the clock.
  ///
  /// @return this tick's intent results.
  std::vector<core::IntentResult_t> tick()
  {
    for (std::size_t a{}; a < core::AXIS_COUNT; ++a)
    {
      if (!m_feedbackLost.at(a))
      {
        const double shaftDeg{std::fmod(std::fmod(m_plantDeg.at(a), 360.0) + 360.0, 360.0)};
        m_captures.at(a).setSample(test::feedback360Sample(shaftDeg, m_nowUs));
      }
    }
    m_imu.setSample(m_tubeElevationDeg
                        ? std::optional{test::imuSampleAt(*m_tubeElevationDeg, m_nowUs)}
                        : std::nullopt);
    const std::span<const core::IntentResult_t> results{m_loop.tick(m_nowUs, m_inputs)};
    for (std::size_t a{}; a < core::AXIS_COUNT; ++a)
    {
      const std::optional<core::Setpoint_t>& setpoint{snapshot().shaped.at(a).setpoint};
      if (setpoint)
      {
        m_plantDeg.at(a) = setpoint->positionDeg;
      }
    }
    m_lastNowUs = m_nowUs;
    m_nowUs += TICK_US;
    return {results.begin(), results.end()};
  }

  /// Run ticks.
  ///
  /// @param[in] count how many.
  void ticks(int count)
  {
    for (int i{}; i < count; ++i)
    {
      std::ignore = tick();
    }
  }

  /// Run one tick and return its single result, failing if there is not exactly one.
  ///
  /// @return the refusal reason, or none when accepted.
  std::optional<RejectReason> tickOne()
  {
    const std::vector<core::IntentResult_t> results{tick()};
    EXPECT_EQ(results.size(), 1U);
    if (results.size() != 1 || results.front().result)
    {
      return std::nullopt;
    }
    return results.front().result.error();
  }

  /// The last snapshot set.
  ///
  /// @return the snapshots.
  [[nodiscard]] const core::ControlSnapshot_t& snapshot() const { return m_loop.snapshot(); }

  /// The mode after the last tick.
  ///
  /// @return the mode.
  [[nodiscard]] Mode mode() const { return snapshot().supervisor.mode; }

  /// The last PWM call on an axis.
  ///
  /// @param[in] axis the axis's index.
  ///
  /// @return the call, or a default `SET_PULSE` of 0 µs when there was none.
  [[nodiscard]] test::PwmCall_t lastPwm(std::size_t axis) const
  {
    const std::vector<test::PwmCall_t>& calls{m_pwms.at(axis).calls()};
    return calls.empty() ? test::PwmCall_t{} : calls.back();
  }

  /// Stop feeding new samples to an axis, so its feedback goes stale.
  ///
  /// @param[in] axis the axis's index.
  void loseFeedback(std::size_t axis)
  {
    m_feedbackLost.at(axis) = true;
    m_captures.at(axis).setSample(std::nullopt);
  }

  std::array<test::FakePulseCapture, core::AXIS_COUNT> m_captures; ///< Per-axis feedback.
  std::array<test::FakePwmOutput, core::AXIS_COUNT> m_pwms;        ///< Per-axis output.
  test::FakeDigitalInput m_elLow;                                  ///< El low switch.
  test::FakeDigitalInput m_elHigh;                                 ///< El high switch.
  test::FakeDigitalInput m_focusLow;                               ///< Focus low switch.
  test::FakeDigitalInput m_focusHigh;                              ///< Focus high switch.
  test::FakeImuSensor m_imu;                                       ///< Tube IMU.
  FakeGate m_gate;                                                 ///< Firmware update gate.
  core::ControlLoop m_loop{CONFIG,
                           {.az = {.capture = m_captures.at(AZ), .pwm = m_pwms.at(AZ)},
                            .el = {.capture = m_captures.at(EL), .pwm = m_pwms.at(EL)},
                            .focus = {.capture = m_captures.at(FOCUS), .pwm = m_pwms.at(FOCUS)},
                            .elLow = m_elLow,
                            .elHigh = m_elHigh,
                            .focusLow = m_focusLow,
                            .focusHigh = m_focusHigh,
                            .imu = m_imu,
                            .ota = &m_gate}};          ///< The control loop under test.
  std::optional<double> m_tubeElevationDeg{45.0};      ///< Next IMU sample, in degrees, or none.
  core::TickInputs_t m_inputs{INPUTS};                 ///< Inputs for the next tick.
  std::array<double, core::AXIS_COUNT> m_plantDeg{};   ///< Plant shaft angle per axis.
  std::array<bool, core::AXIS_COUNT> m_feedbackLost{}; ///< Axes with no new samples.
  uint64_t m_nowUs{1'000'000};                         ///< Time of the next tick, in µs.
  uint64_t m_lastNowUs{};                              ///< Time of the last tick, in µs.
};

// --- Tick order and results ---

TEST_F(ControlLoopTest, IntentIsDecidedAndVisibleInTheSameTick)
{
  submit(core::ManualMoveIntent_t{.target = core::AzEl_t{.azDeg = 5.0, .elDeg = 0.0}}, 42);
  const std::vector<core::IntentResult_t> results{tick()};
  ASSERT_EQ(results.size(), 1U);
  EXPECT_EQ(results.front().tag, 42U);
  EXPECT_TRUE(results.front().result.has_value());
  EXPECT_EQ(results.front().nowUs, m_lastNowUs);
  EXPECT_EQ(snapshot().nowUs, m_lastNowUs);
  EXPECT_EQ(mode(), Mode::MANUAL);
  EXPECT_TRUE(snapshot().manual);
}

TEST_F(ControlLoopTest, EveryIntentGetsOneResultInQueueOrder)
{
  submit(core::StopManualIntent_t{}, 1);
  append({pt(2'000'000, 1.0)});
  submit(core::ClearFaultIntent_t{}, 3);
  const std::vector<core::IntentResult_t> results{tick()};
  ASSERT_EQ(results.size(), 3U);
  EXPECT_EQ(results.at(0).tag, 1U);
  EXPECT_EQ(results.at(0).result, std::unexpected{RejectReason::WRONG_MODE});
  EXPECT_TRUE(results.at(1).result.has_value());
  EXPECT_EQ(results.at(2).result, std::unexpected{RejectReason::NOT_IN_FAULT});
  // Drained: the next tick has no results.
  EXPECT_TRUE(tick().empty());
}

TEST_F(ControlLoopTest, FullQueueIsBusy)
{
  for (std::size_t i{}; i < core::INTENT_QUEUE_CAPACITY; ++i)
  {
    submit(core::StopManualIntent_t{});
  }
  const core::RequestResult full{m_loop.submit({.tag = 0, .body = core::StopManualIntent_t{}})};
  ASSERT_FALSE(full);
  EXPECT_EQ(full.error(), core::RejectReason::BUSY);
  EXPECT_EQ(tick().size(), core::INTENT_QUEUE_CAPACITY);
  EXPECT_TRUE(m_loop.submit({.tag = 0, .body = core::StopManualIntent_t{}}));
}

TEST_F(ControlLoopTest, OverrunsAreCounted)
{
  m_loop.noteOverrun();
  m_loop.noteOverrun();
  ticks(1);
  EXPECT_EQ(snapshot().overruns, 2U);
}

// --- Faults ---

TEST_F(ControlLoopTest, LostFeedbackFaultsAndStopsInTheSameTick)
{
  submit(core::ManualMoveIntent_t{.target = core::AzElRate_t{.azDps = 10.0, .elDps = 0.0}});
  ticks(20);
  ASSERT_EQ(mode(), Mode::MANUAL);
  ASSERT_EQ(lastPwm(AZ).kind, test::PwmCall_t::Kind::SET_PULSE);

  loseFeedback(AZ);
  ticks(1);
  EXPECT_EQ(mode(), Mode::FAULT);
  EXPECT_EQ(lastPwm(AZ).kind, test::PwmCall_t::Kind::STOP);
  EXPECT_EQ(lastPwm(EL).kind, test::PwmCall_t::Kind::STOP);
  EXPECT_FALSE(snapshot().manual);
}

TEST_F(ControlLoopTest, FaultClearsTheTrajectoryAndFocusTarget)
{
  append({pt(5'000'000, 1.0)});
  submit(core::FocusIntent_t{.move = {.kind = core::FocusMoveKind::GO_TO, .deg = 90.0}});
  ticks(2);
  ASSERT_EQ(snapshot().trajectory.buffered, 1U);
  ASSERT_TRUE(snapshot().focusTargetDeg);

  loseFeedback(EL);
  ticks(1);
  EXPECT_EQ(mode(), Mode::FAULT);
  EXPECT_EQ(snapshot().trajectory.buffered, 0U);
  EXPECT_FALSE(snapshot().focusTargetDeg);
  EXPECT_EQ(lastPwm(FOCUS).kind, test::PwmCall_t::Kind::STOP);
}

TEST_F(ControlLoopTest, ClearFaultIsDecidedWithThisTicksFeedback)
{
  loseFeedback(AZ);
  ticks(1);
  ASSERT_EQ(mode(), Mode::FAULT);
  m_feedbackLost.at(AZ) = false;
  ticks(3);

  // Feedback lost again in the same tick as ClearFault: still active.
  loseFeedback(AZ);
  submit(core::ClearFaultIntent_t{});
  EXPECT_EQ(tickOne(), RejectReason::FAULT_ACTIVE);

  m_feedbackLost.at(AZ) = false;
  ticks(3);
  submit(core::ClearFaultIntent_t{});
  EXPECT_EQ(tickOne(), std::nullopt);
  EXPECT_EQ(mode(), Mode::HOLD);
  // Nothing moves after the fault until a new command.
  EXPECT_EQ(lastPwm(FOCUS).kind, test::PwmCall_t::Kind::STOP);
}

// --- IMU ---

TEST_F(ControlLoopTest, ImuSnapshotIsPublished)
{
  m_tubeElevationDeg = 30.0;
  ticks(1);
  EXPECT_NEAR(snapshot().imu.tubeElevationDeg, 30.0, 1e-9);
  EXPECT_TRUE(snapshot().imu.plausible);
}

TEST_F(ControlLoopTest, HorizonUsesFilteredImu)
{
  submit(core::ManualMoveIntent_t{.target = core::AzElRate_t{.azDps = 0.0, .elDps = 0.0}});
  ticks(1);
  ASSERT_EQ(mode(), Mode::MANUAL);
  ASSERT_TRUE(snapshot().supervisor.permits.at(EL).allowNegative);

  // Samples every other tick (20 ms), as from the real sensor.
  bool sawFilteredAboveLimit{};
  for (int i{}; i < 20; ++i)
  {
    m_tubeElevationDeg = std::nullopt;
    ticks(1);
    m_tubeElevationDeg = 5.0;
    ticks(1);
    const bool aboveLimit{snapshot().imu.tubeElevationDeg > 10.0};
    sawFilteredAboveLimit = sawFilteredAboveLimit || aboveLimit;
    EXPECT_EQ(snapshot().supervisor.permits.at(EL).allowNegative, aboveLimit) << i;
    EXPECT_TRUE(snapshot().supervisor.permits.at(EL).allowPositive);
  }
  EXPECT_TRUE(sawFilteredAboveLimit);
  EXPECT_LE(snapshot().imu.tubeElevationDeg, 10.0);
}

TEST_F(ControlLoopTest, SilentImuFaults)
{
  ticks(1);
  m_tubeElevationDeg = std::nullopt;
  // Stale after 200 ms, then tolerated for 500 ms.
  ticks(70);
  EXPECT_FALSE(snapshot().imu.plausible);
  EXPECT_EQ(mode(), Mode::HOLD);
  ticks(5);
  ASSERT_EQ(mode(), Mode::FAULT);
  EXPECT_EQ(snapshot().supervisor.faultReason,
            (core::FaultReason_t{.kind = core::FaultKind::IMU_IMPLAUSIBLE, .axis = std::nullopt}));
}

// --- Two-owner sequencing ---

TEST_F(ControlLoopTest, RefusedFocusMoveInFaultLeavesNoTargetForLater)
{
  loseFeedback(AZ);
  ticks(1);
  ASSERT_EQ(mode(), Mode::FAULT);
  submit(core::FocusIntent_t{.move = {.kind = core::FocusMoveKind::GO_TO, .deg = 90.0}});
  EXPECT_EQ(tickOne(), RejectReason::WRONG_MODE);
  EXPECT_FALSE(snapshot().focusTargetDeg);
}

TEST_F(ControlLoopTest, RefusedManualMoveNeverReachesManualControl)
{
  append({pt(5'000'000, 1.0)});
  submit(core::StartTrajectoryIntent_t{});
  ticks(1);
  ASSERT_EQ(mode(), Mode::TRAJECTORY);

  submit(core::ManualMoveIntent_t{.target = core::AzElRate_t{.azDps = 1.0, .elDps = 0.0}});
  EXPECT_EQ(tickOne(), RejectReason::ABORT_TRAJECTORY_FIRST);
  EXPECT_FALSE(snapshot().manual);
  EXPECT_EQ(mode(), Mode::TRAJECTORY);
}

TEST_F(ControlLoopTest, AppendAndStartInOneBurstStart)
{
  append({pt(5'000'000, 1.0)});
  submit(core::StartTrajectoryIntent_t{});
  const std::vector<core::IntentResult_t> results{tick()};
  ASSERT_EQ(results.size(), 2U);
  EXPECT_TRUE(results.at(0).result.has_value());
  EXPECT_TRUE(results.at(1).result.has_value());
  EXPECT_EQ(mode(), Mode::TRAJECTORY);
}

TEST_F(ControlLoopTest, StartWithAnEmptyBufferIsRefused)
{
  submit(core::StartTrajectoryIntent_t{});
  EXPECT_EQ(tickOne(), RejectReason::TRAJECTORY_EMPTY);
}

TEST_F(ControlLoopTest, FocusJogResolvesAgainstThisTicksFocusAngle)
{
  m_plantDeg.at(FOCUS) = 0.0;
  ticks(1);
  submit(core::FocusIntent_t{.move = {.kind = core::FocusMoveKind::JOG, .deg = 30.0}});
  ticks(1);
  EXPECT_NEAR(snapshot().focusTargetDeg.value_or(NAN), 30.0, 0.5);
}

// --- Setpoint sources per mode ---

TEST_F(ControlLoopTest, HoldStopsAzElOutputs)
{
  ticks(3);
  EXPECT_EQ(mode(), Mode::HOLD);
  EXPECT_EQ(lastPwm(AZ).kind, test::PwmCall_t::Kind::STOP);
  EXPECT_EQ(lastPwm(EL).kind, test::PwmCall_t::Kind::STOP);
  EXPECT_FALSE(snapshot().shaped.at(AZ).setpoint);
}

TEST_F(ControlLoopTest, FocusMovesInHoldAndEndsSettled)
{
  submit(core::FocusIntent_t{.move = {.kind = core::FocusMoveKind::GO_TO, .deg = 10.0}});
  ticks(1);
  EXPECT_EQ(mode(), Mode::HOLD);
  EXPECT_TRUE(snapshot().shaped.at(FOCUS).setpoint);
  ticks(200);
  EXPECT_FALSE(snapshot().focusTargetDeg);
  EXPECT_NEAR(m_plantDeg.at(FOCUS), 10.0, 1e-9);
  EXPECT_EQ(lastPwm(FOCUS).kind, test::PwmCall_t::Kind::STOP);
}

TEST_F(ControlLoopTest, FocusMoveStoppedByItsSwitchEndsAndAllowsConfigSave)
{
  submit(core::FocusIntent_t{.move = {.kind = core::FocusMoveKind::GO_TO, .deg = 90.0}});
  ticks(20);
  ASSERT_TRUE(snapshot().focusTargetDeg);
  ASSERT_EQ(lastPwm(FOCUS).kind, test::PwmCall_t::Kind::SET_PULSE);

  m_focusHigh.setActive(true);
  ticks(1);
  EXPECT_EQ(mode(), Mode::HOLD);
  EXPECT_FALSE(snapshot().focusTargetDeg);
  EXPECT_EQ(lastPwm(FOCUS).kind, test::PwmCall_t::Kind::STOP);
  submit(core::SaveConfigIntent_t{});
  EXPECT_EQ(tickOne(), std::nullopt);
}

TEST_F(ControlLoopTest, ManualRateMovesThenStopReturnsToHold)
{
  submit(core::ManualMoveIntent_t{.target = core::AzElRate_t{.azDps = 10.0, .elDps = 0.0}});
  ticks(100);
  const std::optional<core::Setpoint_t>& setpoint{snapshot().shaped.at(AZ).setpoint};
  EXPECT_NEAR(setpoint ? setpoint->velocityDps : NAN, 10.0, 1e-9);
  EXPECT_GT(m_plantDeg.at(AZ), 5.0);

  submit(core::StopManualIntent_t{});
  ticks(1);
  EXPECT_EQ(mode(), Mode::HOLD);
  EXPECT_FALSE(snapshot().manual);
  EXPECT_EQ(lastPwm(AZ).kind, test::PwmCall_t::Kind::STOP);
}

TEST_F(ControlLoopTest, ManualGoToSettlesAndStaysInManual)
{
  submit(core::ManualMoveIntent_t{.target = core::AzEl_t{.azDeg = 4.0, .elDeg = 2.0}});
  ticks(200);
  EXPECT_EQ(mode(), Mode::MANUAL);
  EXPECT_FALSE(snapshot().manual);
  EXPECT_NEAR(m_plantDeg.at(AZ), 4.0, 1e-9);
  EXPECT_NEAR(m_plantDeg.at(EL), 2.0, 1e-9);
  EXPECT_EQ(lastPwm(AZ).kind, test::PwmCall_t::Kind::STOP);
}

// --- Configuration ---

TEST_F(ControlLoopTest, ApplyConfigIsAcceptedAndTakesEffectThisTick)
{
  core::ControlLoopConfig_t config{CONFIG};
  config.supervisor.caps.at(AZ).maxRateDps = 10.0;
  submit(core::ApplyConfigIntent_t{.config = config});
  EXPECT_EQ(tickOne(), std::nullopt);

  submit(core::ManualMoveIntent_t{.target = core::AzElRate_t{.azDps = 50.0, .elDps = 0.0}});
  for (int i{}; i < 100; ++i)
  {
    ticks(1);
    const std::optional<core::Setpoint_t>& setpoint{snapshot().shaped.at(AZ).setpoint};
    EXPECT_LE(setpoint ? std::abs(setpoint->velocityDps) : 0.0, 10.0 + 1e-9);
  }
  EXPECT_GT(m_plantDeg.at(AZ), 5.0);
}

TEST_F(ControlLoopTest, ApplyConfigReachesTheImu)
{
  ticks(5);
  core::ControlLoopConfig_t config{CONFIG};
  config.imu.staleTimeoutUs = 50'000;
  submit(core::ApplyConfigIntent_t{.config = config});
  m_tubeElevationDeg.reset();
  ticks(10);
  EXPECT_FALSE(snapshot().imu.plausible);
}

TEST_F(ControlLoopTest, ApplyConfigReachesTheShapersAndAxes)
{
  // Holding still in Manual, with the axis pushed 2° off its setpoint.
  submit(core::ManualMoveIntent_t{.target = core::AzElRate_t{.azDps = 0.0, .elDps = 0.0}});
  ticks(5);
  m_plantDeg.at(AZ) += 2.0;
  ticks(1);
  EXPECT_FALSE(snapshot().shaped.at(AZ).settled);
  const uint32_t before{snapshot().axes.at(AZ).outputUs.value_or(0)};

  core::ControlLoopConfig_t config{CONFIG};
  config.shapers.at(AZ).settleToleranceDeg = 5.0;
  config.axes.at(AZ).output.centerUs = 1600;
  submit(core::ApplyConfigIntent_t{.config = config});
  m_plantDeg.at(AZ) += 2.0;
  ticks(1);
  EXPECT_TRUE(snapshot().shaped.at(AZ).settled);
  EXPECT_EQ(snapshot().axes.at(AZ).outputUs.value_or(0), before + 100);
}

TEST_F(ControlLoopTest, TighterCapsMidMoveDoNotOvershootOrJump)
{
  submit(core::ManualMoveIntent_t{.target = core::AzEl_t{.azDeg = 60.0, .elDeg = 0.0}});
  while (m_plantDeg.at(AZ) < 50.0 && m_nowUs < 10'000'000)
  {
    ticks(1);
  }
  core::ControlLoopConfig_t config{CONFIG};
  config.supervisor.caps.at(AZ) = {.maxRateDps = 5.0, .maxAccelDps2 = 1.0};
  submit(core::ApplyConfigIntent_t{.config = config});

  double previousDps{20.0};
  double peakDeg{};
  for (int i{}; i < 1000; ++i)
  {
    ticks(1);
    const std::optional<core::Setpoint_t>& setpoint{snapshot().shaped.at(AZ).setpoint};
    const double dps{setpoint ? setpoint->velocityDps : 0.0};
    // The caps the move started with: 40 °/s² over a 10 ms tick.
    EXPECT_LE(std::abs(dps - previousDps), 0.4 + 1e-6);
    previousDps = dps;
    peakDeg = std::max(peakDeg, m_plantDeg.at(AZ));
  }
  EXPECT_NEAR(peakDeg, 60.0, 1e-6);
  EXPECT_NEAR(m_plantDeg.at(AZ), 60.0, 1e-6);
}

TEST_F(ControlLoopTest, TighterAccelerationGovernsTheNextMove)
{
  submit(core::ManualMoveIntent_t{.target = core::AzElRate_t{.azDps = 10.0, .elDps = 0.0}});
  ticks(50);
  core::ControlLoopConfig_t config{CONFIG};
  config.supervisor.caps.at(AZ).maxAccelDps2 = 10.0;
  submit(core::ApplyConfigIntent_t{.config = config});
  submit(core::StopManualIntent_t{});
  ticks(2);
  submit(core::ManualMoveIntent_t{.target = core::AzElRate_t{.azDps = 10.0, .elDps = 0.0}});
  ticks(6);
  const std::optional<core::Setpoint_t>& setpoint{snapshot().shaped.at(AZ).setpoint};
  EXPECT_GT(setpoint ? setpoint->velocityDps : 0.0, 0.0);
  EXPECT_LE(setpoint ? setpoint->velocityDps : 99.0, 0.6 + 1e-9);
}

TEST_F(ControlLoopTest, SaveConfigIsGatedBySupervisor)
{
  submit(core::ManualMoveIntent_t{.target = core::AzElRate_t{.azDps = 10.0, .elDps = 0.0}});
  ticks(10);
  submit(core::SaveConfigIntent_t{});
  EXPECT_EQ(tickOne(), RejectReason::AXES_MOVING);

  submit(core::StopManualIntent_t{});
  ticks(1);
  ASSERT_EQ(mode(), Mode::HOLD);
  submit(core::SaveConfigIntent_t{});
  EXPECT_EQ(tickOne(), std::nullopt);
}

// --- OTA ---

namespace
{
constexpr core::Sha256Digest OTA_HASH{1,  2,  3,  4,  5,  6,  7,  8,  9,  10, 11,
                                      12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22,
                                      23, 24, 25, 26, 27, 28, 29, 30, 31, 32};
} // namespace

TEST_F(ControlLoopTest, BeginUpdateWithoutGateIsRefused)
{
  std::array<test::FakePwmOutput, core::AXIS_COUNT> pwms;
  core::ControlLoop loop{CONFIG,
                         {.az = {.capture = m_captures.at(AZ), .pwm = pwms.at(AZ)},
                          .el = {.capture = m_captures.at(EL), .pwm = pwms.at(EL)},
                          .focus = {.capture = m_captures.at(FOCUS), .pwm = pwms.at(FOCUS)},
                          .elLow = m_elLow,
                          .elHigh = m_elHigh,
                          .focusLow = m_focusLow,
                          .focusHigh = m_focusHigh,
                          .imu = m_imu}};
  ASSERT_TRUE(loop.submit({.tag = 5, .body = core::BeginUpdateIntent_t{.sizeBytes = 10}}));
  const std::span<const core::IntentResult_t> results{loop.tick(m_nowUs, m_inputs)};
  ASSERT_EQ(results.size(), 1U);
  EXPECT_EQ(results.front().result, std::unexpected{RejectReason::OTA_FAILED});
  // The loop here has no feedback samples, so it faults; it must not enter Updating.
  EXPECT_NE(loop.snapshot().supervisor.mode, Mode::UPDATING);
}

TEST_F(ControlLoopTest, BeginUpdateAcceptedStartsGate)
{
  ticks(1);
  const uint64_t expectedUs{m_nowUs};
  submit(core::BeginUpdateIntent_t{.sizeBytes = 1234, .sha256 = OTA_HASH});
  EXPECT_EQ(tickOne(), std::nullopt);
  ASSERT_EQ(m_gate.calls().size(), 1U);
  EXPECT_EQ(m_gate.calls().front().nowUs, expectedUs);
  EXPECT_EQ(m_gate.calls().front().sizeBytes, 1234U);
  EXPECT_EQ(m_gate.calls().front().sha256, OTA_HASH);
  EXPECT_EQ(mode(), Mode::UPDATING);
}

TEST_F(ControlLoopTest, BeginUpdateGateRefusalIsReported)
{
  m_gate.setResult(std::unexpected{RejectReason::OTA_FAILED});
  submit(core::BeginUpdateIntent_t{.sizeBytes = 1234, .sha256 = OTA_HASH});
  EXPECT_EQ(tickOne(), RejectReason::OTA_FAILED);
  m_inputs.otaFailed = true;
  ticks(1);
  EXPECT_EQ(mode(), Mode::HOLD);
}

TEST_F(ControlLoopTest, BeginUpdateInTrajectoryNeverReachesGate)
{
  append({pt(5'000'000, 1.0)});
  submit(core::StartTrajectoryIntent_t{});
  ticks(1);
  ASSERT_EQ(mode(), Mode::TRAJECTORY);
  submit(core::BeginUpdateIntent_t{.sizeBytes = 1234, .sha256 = OTA_HASH});
  EXPECT_EQ(tickOne(), RejectReason::STOP_MOTION_FIRST);
  EXPECT_TRUE(m_gate.calls().empty());
}

TEST_F(ControlLoopTest, ApplyConfigKeepsTheModeAndPosition)
{
  submit(core::ManualMoveIntent_t{.target = core::AzElRate_t{.azDps = 10.0, .elDps = 0.0}});
  ticks(50);
  const double before{snapshot().axes.at(AZ).angleDeg};

  core::ControlLoopConfig_t config{CONFIG};
  config.axes.at(AZ).pid.kP = 0.02;
  submit(core::ApplyConfigIntent_t{.config = config});
  EXPECT_EQ(tickOne(), std::nullopt);
  EXPECT_EQ(mode(), Mode::MANUAL);
  EXPECT_NEAR(snapshot().axes.at(AZ).angleDeg, before, 1.0);
}

// --- End to end ---

TEST_F(ControlLoopTest, TrajectoryRunsThroughTheBufferAndEndsInHold)
{
  const uint64_t t0{m_nowUs + 500'000};
  // Slew to 2°, then track at 2 °/s for 2 s.
  append({pt(t0, 2.0, 1.0), pt(t0 + 1'000'000, 4.0, 2.0), pt(t0 + 2'000'000, 6.0, 3.0)});
  submit(core::StartTrajectoryIntent_t{});
  ticks(1);
  ASSERT_EQ(mode(), Mode::TRAJECTORY);

  // Mid-trajectory the setpoint follows the points.
  while (m_nowUs < t0 + 1'500'000)
  {
    ticks(1);
  }
  ASSERT_EQ(mode(), Mode::TRAJECTORY);
  EXPECT_NEAR(m_plantDeg.at(AZ), 5.0, 0.05);
  EXPECT_NEAR(m_plantDeg.at(EL), 2.5, 0.05);

  // Past the last point and settled: Hold, buffer cleared, outputs off.
  ticks(100);
  EXPECT_EQ(mode(), Mode::HOLD);
  EXPECT_EQ(snapshot().trajectory.buffered, 0U);
  EXPECT_NEAR(m_plantDeg.at(AZ), 6.0, 1e-9);
  EXPECT_EQ(lastPwm(AZ).kind, test::PwmCall_t::Kind::STOP);
}

TEST_F(ControlLoopTest, AbortTrajectoryReturnsToHoldAndClearsTheBuffer)
{
  append({pt(5'000'000, 1.0)});
  submit(core::StartTrajectoryIntent_t{});
  ticks(10);
  submit(core::AbortTrajectoryIntent_t{});
  EXPECT_EQ(tickOne(), std::nullopt);
  EXPECT_EQ(mode(), Mode::HOLD);
  EXPECT_EQ(snapshot().trajectory.buffered, 0U);
  EXPECT_EQ(lastPwm(AZ).kind, test::PwmCall_t::Kind::STOP);
}

TEST_F(ControlLoopTest, AbortInHoldClearsStaleBufferedPoints)
{
  append({pt(5'000'000, 1.0)});
  EXPECT_EQ(tickOne(), std::nullopt);
  ASSERT_EQ(snapshot().trajectory.buffered, 1U);
  submit(core::AbortTrajectoryIntent_t{});
  EXPECT_EQ(tickOne(), std::nullopt);
  EXPECT_EQ(mode(), Mode::HOLD);
  EXPECT_EQ(snapshot().trajectory.buffered, 0U);
  submit(core::StartTrajectoryIntent_t{});
  EXPECT_EQ(tickOne(), RejectReason::TRAJECTORY_EMPTY);
}

TEST_F(ControlLoopTest, StartInTheTickOfAnAbortIsRefused)
{
  append({pt(5'000'000, 1.0)});
  ticks(1);
  submit(core::AbortTrajectoryIntent_t{});
  submit(core::StartTrajectoryIntent_t{});
  const std::vector<core::IntentResult_t> results{tick()};
  ASSERT_EQ(results.size(), 2U);
  EXPECT_EQ(results.at(1).result, std::unexpected{RejectReason::TRAJECTORY_EMPTY});
  EXPECT_EQ(mode(), Mode::HOLD);
}

TEST_F(ControlLoopTest, AbortInManualClearsBufferAndKeepsMoving)
{
  submit(core::ManualMoveIntent_t{.target = core::AzElRate_t{.azDps = 10.0, .elDps = 0.0}});
  ticks(100);
  append({pt(5'000'000, 1.0)});
  EXPECT_EQ(tickOne(), std::nullopt);
  ASSERT_EQ(snapshot().trajectory.buffered, 1U);
  submit(core::AbortTrajectoryIntent_t{});
  EXPECT_EQ(tickOne(), std::nullopt);
  EXPECT_EQ(mode(), Mode::MANUAL);
  EXPECT_EQ(snapshot().trajectory.buffered, 0U);
  const std::optional<core::Setpoint_t>& setpoint{snapshot().shaped.at(AZ).setpoint};
  EXPECT_NEAR(setpoint ? setpoint->velocityDps : NAN, 10.0, 1e-9);
}

TEST_F(ControlLoopTest, LimitSwitchBlocksItsDirection)
{
  m_elHigh.setActive(true);
  submit(core::ManualMoveIntent_t{.target = core::AzElRate_t{.azDps = 0.0, .elDps = 5.0}});
  ticks(50);
  EXPECT_EQ(mode(), Mode::MANUAL);
  EXPECT_TRUE(snapshot().axes.at(EL).limitHigh);
  EXPECT_FALSE(snapshot().axes.at(EL).limitLow);
  EXPECT_NEAR(m_plantDeg.at(EL), 0.0, 1e-9);
}

TEST_F(ControlLoopTest, ManualGoToHeldByALimitSwitchEndsAndDoesNotResumeOnRelease)
{
  submit(core::ManualMoveIntent_t{.target = core::AzEl_t{.azDeg = 0.0, .elDeg = -20.0}});
  ticks(20);
  m_elLow.setActive(true);
  ticks(200);
  const double heldDeg{m_plantDeg.at(EL)};
  EXPECT_EQ(mode(), Mode::MANUAL);
  EXPECT_FALSE(snapshot().manual);
  EXPECT_EQ(lastPwm(EL).kind, test::PwmCall_t::Kind::STOP);

  m_elLow.setActive(false);
  ticks(200);
  EXPECT_DOUBLE_EQ(m_plantDeg.at(EL), heldDeg);
}

TEST_F(ControlLoopTest, ManualGoToWithElevationBlockedStillTurnsAzimuth)
{
  m_elLow.setActive(true);
  submit(core::ManualMoveIntent_t{.target = core::AzEl_t{.azDeg = 60.0, .elDeg = -20.0}});
  ticks(600);
  EXPECT_FALSE(snapshot().manual);
  EXPECT_NEAR(m_plantDeg.at(AZ), 60.0, 1e-9);
  EXPECT_NEAR(m_plantDeg.at(EL), 0.0, 0.01); // the measured start, rounded to whole µs
}

TEST_F(ControlLoopTest, ManualGoToResumesAfterABriefBlock)
{
  submit(core::ManualMoveIntent_t{.target = core::AzEl_t{.azDeg = 0.0, .elDeg = -20.0}});
  ticks(20);
  m_elLow.setActive(true);
  ticks(50);
  m_elLow.setActive(false);
  ticks(400);
  EXPECT_NEAR(m_plantDeg.at(EL), -20.0, 1e-9);
}

TEST_F(ControlLoopTest, LinkLossEndsManual)
{
  submit(core::ManualMoveIntent_t{.target = core::AzElRate_t{.azDps = 5.0, .elDps = 0.0}});
  ticks(10);
  m_inputs.link = core::LinkState::DISCONNECTED;
  ticks(1);
  EXPECT_EQ(mode(), Mode::HOLD);
  EXPECT_FALSE(snapshot().manual);
}

} // namespace
