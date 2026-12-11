/// @file
/// Axis measures one axis through PulseCapture and drives it through PwmOutput.

#include "core/axis/axis.hpp"
#include "core/permit.hpp"
#include "fakes/fake_pulse_capture.hpp"
#include "fakes/fake_pwm_output.hpp"
#include "feedback_360_sample.hpp"

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <optional>

using ::testing::ElementsAre;

namespace
{

constexpr double TOLERANCE_DEG{0.5};
constexpr uint64_t TICK_US{10'000};
constexpr uint32_t CENTER_US{1500};

constexpr core::AxisConfig_t CONFIG{
    .feedback = {.dutyMin = test::FEEDBACK_DUTY_MIN,
                 .dutyMax = test::FEEDBACK_DUTY_MAX,
                 .periodMinUs = 1000,
                 .periodMaxUs = 1200,
                 .staleTimeoutUs = 20'000,
                 .maxShaftSpeedDps = 900.0},
    .pid = {.kP = 0.05, .kI = 0.1, .integralLimit = 0.2},
    .output = {.centerUs = CENTER_US,
               .deadbandUs = 30,
               .maxOffsetUs = 220,
               .minSpeedDps = 45.0,
               .maxSpeedDps = 710.0},
    .gearRatio = 4.0,
    .reversed = false,
};

constexpr core::Permit_t MOVE{.outputsOff = false,
                              .allowPositive = true,
                              .allowNegative = true,
                              .maxRateDps = 10.0,
                              .maxAccelDps2 = 10.0};

/// A stationary setpoint.
///
/// @param[in] positionDeg the setpoint angle, in degrees.
///
/// @return the setpoint, with zero velocity.
core::Setpoint_t at(double positionDeg)
{
  return {.positionDeg = positionDeg, .velocityDps = 0.0};
}

/// Fakes and a clock for one axis under test.
class AxisTest : public ::testing::Test
{
protected:
  /// Make the next sample read `shaftDeg`, timed now.
  ///
  /// @param[in] shaftDeg the shaft angle, in [0, 360) degrees.
  void feedback(double shaftDeg)
  {
    m_capture.setSample(test::feedback360Sample(shaftDeg, m_nowUs));
  }

  /// Advance time by one tick.
  void tick() { m_nowUs += TICK_US; }

  test::FakePulseCapture m_capture; ///< Feedback the axis reads.
  // cppcheck-suppress unusedStructMember ; false positive: the TEST_F bodies use it.
  test::FakePwmOutput m_pwm; ///< Output the axis drives.
  uint64_t m_nowUs{1'000};   ///< Current telescope time, in µs.
};

} // namespace

TEST_F(AxisTest, AngleIsShaftAngleDividedByGearRatio)
{
  core::Axis axis{CONFIG, m_capture, m_pwm};
  feedback(100.0);
  (void)axis.measure(m_nowUs);
  tick();
  feedback(140.0);

  const core::AxisSnapshot_t snap{axis.measure(m_nowUs)};

  EXPECT_TRUE(snap.feedbackOk);
  EXPECT_NEAR(snap.angleDeg, 10.0, TOLERANCE_DEG);
}

TEST_F(AxisTest, ReversedAxisNegatesAngle)
{
  core::AxisConfig_t config{CONFIG};
  config.reversed = true;
  core::Axis axis{config, m_capture, m_pwm};
  feedback(100.0);
  (void)axis.measure(m_nowUs);
  tick();
  feedback(140.0);

  EXPECT_NEAR(axis.measure(m_nowUs).angleDeg, -10.0, TOLERANCE_DEG);
}

TEST_F(AxisTest, NoFeedbackIsReported)
{
  core::Axis axis{CONFIG, m_capture, m_pwm};

  EXPECT_FALSE(axis.measure(m_nowUs).feedbackOk);
}

TEST_F(AxisTest, LostTurnCountIsReportedAsEpoch)
{
  core::Axis axis{CONFIG, m_capture, m_pwm};
  feedback(100.0);
  (void)axis.measure(m_nowUs);
  m_nowUs += 300'000;
  feedback(100.0);

  const core::AxisSnapshot_t snap{axis.measure(m_nowUs)};

  EXPECT_FALSE(snap.feedbackOk);
  EXPECT_EQ(snap.epoch, 1U);
}

TEST_F(AxisTest, NoSetpointStopsOutput)
{
  core::Axis axis{CONFIG, m_capture, m_pwm};
  feedback(100.0);
  (void)axis.measure(m_nowUs);

  const core::AxisSnapshot_t snap{axis.actuate(m_nowUs, std::nullopt, MOVE)};

  EXPECT_THAT(m_pwm.calls(), ElementsAre(test::PwmCall_t{.kind = test::PwmCall_t::Kind::STOP}));
  EXPECT_EQ(snap.outputUs, std::nullopt);
  EXPECT_EQ(snap.setpointDeg, std::nullopt);
}

TEST_F(AxisTest, OutputsOffPermitStopsOutput)
{
  core::Axis axis{CONFIG, m_capture, m_pwm};
  feedback(100.0);
  (void)axis.measure(m_nowUs);

  (void)axis.actuate(m_nowUs, at(4.0), core::Permit_t{});

  EXPECT_THAT(m_pwm.calls(), ElementsAre(test::PwmCall_t{.kind = test::PwmCall_t::Kind::STOP}));
}

TEST_F(AxisTest, DrivesTowardSetpointAbove)
{
  core::Axis axis{CONFIG, m_capture, m_pwm};
  feedback(100.0);
  (void)axis.measure(m_nowUs);

  const core::AxisSnapshot_t snap{axis.actuate(m_nowUs, at(4.0), MOVE)};

  // 4° × 0.05 = 0.2 → 30 + 0.2 × 190 = 68 µs above center.
  ASSERT_EQ(m_pwm.calls().size(), 1U);
  EXPECT_EQ(m_pwm.calls()[0].kind, test::PwmCall_t::Kind::SET_PULSE);
  EXPECT_EQ(m_pwm.calls()[0].widthUs, CENTER_US + 68);
  EXPECT_EQ(snap.outputUs, CENTER_US + 68);
  EXPECT_EQ(snap.setpointDeg, 4.0);
}

TEST_F(AxisTest, DrivesTowardSetpointBelow)
{
  core::Axis axis{CONFIG, m_capture, m_pwm};
  feedback(100.0);
  (void)axis.measure(m_nowUs);

  (void)axis.actuate(m_nowUs, at(-4.0), MOVE);

  EXPECT_EQ(m_pwm.calls().back().widthUs, CENTER_US - 68);
}

TEST_F(AxisTest, ReversedAxisDrivesServoTheOtherWay)
{
  core::AxisConfig_t config{CONFIG};
  config.reversed = true;
  core::Axis axis{config, m_capture, m_pwm};
  feedback(100.0);
  (void)axis.measure(m_nowUs);

  (void)axis.actuate(m_nowUs, at(4.0), MOVE);

  EXPECT_EQ(m_pwm.calls().back().widthUs, CENTER_US - 68);
}

TEST_F(AxisTest, BlockedDirectionGivesCenterPulse)
{
  core::Axis axis{CONFIG, m_capture, m_pwm};
  feedback(100.0);
  (void)axis.measure(m_nowUs);
  core::Permit_t permit{MOVE};
  permit.allowPositive = false;

  const core::AxisSnapshot_t snap{axis.actuate(m_nowUs, at(4.0), permit)};

  EXPECT_THAT(m_pwm.calls(), ElementsAre(test::PwmCall_t{.kind = test::PwmCall_t::Kind::SET_PULSE,
                                                         .widthUs = CENTER_US}));
  EXPECT_EQ(snap.outputUs, CENTER_US);
}

TEST_F(AxisTest, OtherDirectionStillMovesWhenOneIsBlocked)
{
  core::Axis axis{CONFIG, m_capture, m_pwm};
  feedback(100.0);
  (void)axis.measure(m_nowUs);
  core::Permit_t permit{MOVE};
  permit.allowPositive = false;

  (void)axis.actuate(m_nowUs, at(-4.0), permit);

  EXPECT_EQ(m_pwm.calls().back().widthUs, CENTER_US - 68);
}

TEST_F(AxisTest, BlockedDirectionDoesNotWindUpTheIntegrator)
{
  core::Axis axis{CONFIG, m_capture, m_pwm};
  feedback(100.0);
  core::Permit_t permit{MOVE};
  permit.allowPositive = false;
  for (int i{}; i < 100; ++i)
  {
    (void)axis.measure(m_nowUs);
    (void)axis.actuate(m_nowUs, at(4.0), permit);
    tick();
    feedback(100.0);
  }

  // Unblocked and on target: a wound-up integrator would still drive the axis.
  (void)axis.measure(m_nowUs);
  (void)axis.actuate(m_nowUs, at(0.0), MOVE);

  EXPECT_EQ(m_pwm.calls().back().widthUs, CENTER_US);
}

TEST_F(AxisTest, StoppingResetsTheController)
{
  core::Axis axis{CONFIG, m_capture, m_pwm};
  feedback(100.0);
  for (int i{}; i < 100; ++i)
  {
    (void)axis.measure(m_nowUs);
    (void)axis.actuate(m_nowUs, at(1.0), MOVE);
    tick();
    feedback(100.0);
  }
  (void)axis.measure(m_nowUs);
  (void)axis.actuate(m_nowUs, std::nullopt, MOVE);
  tick();
  feedback(100.0);

  // On target after a stop: the integral built up before it is gone.
  (void)axis.measure(m_nowUs);
  (void)axis.actuate(m_nowUs, at(0.0), MOVE);

  EXPECT_EQ(m_pwm.calls().back().widthUs, CENTER_US);
}

TEST_F(AxisTest, KeepsMeasuringWhileOutputsAreOff)
{
  core::Axis axis{CONFIG, m_capture, m_pwm};
  feedback(0.0);
  for (int step{}; step < 8; ++step)
  {
    (void)axis.measure(m_nowUs);
    (void)axis.actuate(m_nowUs, std::nullopt, core::Permit_t{});
    tick();
    feedback(std::fmod((step + 1) * 90.0, 360.0));
  }

  // Eight quarter turns of the shaft pushed by hand: two shaft turns, half an axis turn.
  EXPECT_NEAR(axis.measure(m_nowUs).angleDeg, 180.0, TOLERANCE_DEG);
}

TEST_F(AxisTest, ApplyKeepsTheAngleReference)
{
  core::Axis axis{CONFIG, m_capture, m_pwm};
  feedback(100.0);
  (void)axis.measure(m_nowUs);
  tick();
  feedback(140.0);
  (void)axis.measure(m_nowUs);

  // Gear ratio, direction, and duty calibration are reboot-only: changing them live would
  // move the angle without the ground station knowing.
  core::AxisConfig_t changed{CONFIG};
  changed.gearRatio = 2.0;
  changed.reversed = true;
  changed.feedback.dutyMin = 0.1;
  changed.feedback.dutyMax = 0.9;
  axis.apply(changed);

  EXPECT_NEAR(axis.measure(m_nowUs).angleDeg, 10.0, TOLERANCE_DEG);
}

TEST_F(AxisTest, ApplyChangesTheControllerLive)
{
  core::Axis axis{CONFIG, m_capture, m_pwm};
  feedback(100.0);
  (void)axis.measure(m_nowUs);
  core::AxisConfig_t changed{CONFIG};
  changed.pid.kP = 0.1;
  axis.apply(changed);

  (void)axis.actuate(m_nowUs, at(4.0), MOVE);

  // 4° × 0.1 = 0.4 → 30 + 0.4 × 190 = 106 µs above center.
  EXPECT_EQ(m_pwm.calls().back().widthUs, CENTER_US + 106);
}

namespace
{

/// CONFIG with a 1° hold band.
constexpr core::AxisConfig_t HOLD_CONFIG{[]
                                         {
                                           core::AxisConfig_t config{CONFIG};
                                           config.holdBandDeg = 1.0;
                                           return config;
                                         }()};

/// Shaft angle that reads as `axisDeg` once the first sample (100° shaft) set the origin.
///
/// @param[in] axisDeg the axis angle, in degrees.
///
/// @return the shaft angle, in degrees.
constexpr double shaftFor(double axisDeg)
{
  return 100.0 + (CONFIG.gearRatio * axisDeg);
}

} // namespace

TEST_F(AxisTest, WithinHoldBandStillDrivesUntilTargetIsReached)
{
  core::Axis axis{HOLD_CONFIG, m_capture, m_pwm};
  feedback(shaftFor(0.0));
  (void)axis.measure(m_nowUs);

  // A small move inside the band still happens: hold waits for the target.
  (void)axis.actuate(m_nowUs, at(0.5), MOVE);

  EXPECT_GT(m_pwm.calls().back().widthUs, CENTER_US);
}

TEST_F(AxisTest, CrossingTheTargetHolds)
{
  core::Axis axis{HOLD_CONFIG, m_capture, m_pwm};
  feedback(shaftFor(0.0));
  (void)axis.measure(m_nowUs);
  (void)axis.actuate(m_nowUs, at(0.5), MOVE);
  tick();
  feedback(shaftFor(0.6));
  (void)axis.measure(m_nowUs);

  const core::AxisSnapshot_t snap{axis.actuate(m_nowUs, at(0.5), MOVE)};

  EXPECT_EQ(m_pwm.calls().back().widthUs, CENTER_US);
  EXPECT_EQ(snap.outputUs, CENTER_US);
}

TEST_F(AxisTest, OnTargetHolds)
{
  core::Axis axis{HOLD_CONFIG, m_capture, m_pwm};
  feedback(shaftFor(0.0));
  (void)axis.measure(m_nowUs);

  (void)axis.actuate(m_nowUs, at(0.0), MOVE);

  EXPECT_EQ(m_pwm.calls().back().widthUs, CENTER_US);
}

TEST_F(AxisTest, HoldsWhileSetpointStaysWithinBand)
{
  core::Axis axis{HOLD_CONFIG, m_capture, m_pwm};
  feedback(shaftFor(0.0));
  (void)axis.measure(m_nowUs);
  (void)axis.actuate(m_nowUs, at(0.0), MOVE);

  // A tracking setpoint creeping away, still within 1°.
  for (const double setpointDeg : {0.3, 0.6, 0.9})
  {
    tick();
    feedback(shaftFor(0.0));
    (void)axis.measure(m_nowUs);
    (void)axis.actuate(m_nowUs, at(setpointDeg), MOVE);
    EXPECT_EQ(m_pwm.calls().back().widthUs, CENTER_US) << "setpoint " << setpointDeg;
  }
}

TEST_F(AxisTest, LeavesHoldOnceErrorExceedsBand)
{
  core::Axis axis{HOLD_CONFIG, m_capture, m_pwm};
  feedback(shaftFor(0.0));
  (void)axis.measure(m_nowUs);
  (void)axis.actuate(m_nowUs, at(0.0), MOVE);
  tick();
  feedback(shaftFor(0.0));
  (void)axis.measure(m_nowUs);

  (void)axis.actuate(m_nowUs, at(-1.2), MOVE);

  EXPECT_LT(m_pwm.calls().back().widthUs, CENTER_US);
}

TEST_F(AxisTest, HoldingDoesNotWindUpTheIntegrator)
{
  core::Axis axis{HOLD_CONFIG, m_capture, m_pwm};
  feedback(shaftFor(0.0));
  (void)axis.measure(m_nowUs);
  (void)axis.actuate(m_nowUs, at(0.5), MOVE); // drives: the controller now has history
  tick();
  feedback(shaftFor(0.6));
  (void)axis.measure(m_nowUs);
  (void)axis.actuate(m_nowUs, at(0.5), MOVE); // crossed: holds
  for (int i{}; i < 100; ++i)
  {
    tick();
    feedback(shaftFor(0.6));
    (void)axis.measure(m_nowUs);
    (void)axis.actuate(m_nowUs, at(0.6 + 0.8), MOVE);
  }
  tick();
  feedback(shaftFor(0.6));
  (void)axis.measure(m_nowUs);

  (void)axis.actuate(m_nowUs, at(0.6 + 1.2), MOVE);

  // Proportional only on leaving: 1.2° × 0.05 = 0.06 → 30 + 0.06 × 190 = 41 µs. Integrating
  // across the held second would have added about 0.12 (another 23 µs).
  EXPECT_EQ(m_pwm.calls().back().widthUs, CENTER_US + 41);
}

TEST_F(AxisTest, StoppingForgetsTheHold)
{
  core::Axis axis{HOLD_CONFIG, m_capture, m_pwm};
  feedback(shaftFor(0.0));
  (void)axis.measure(m_nowUs);
  (void)axis.actuate(m_nowUs, at(0.0), MOVE);
  (void)axis.actuate(m_nowUs, std::nullopt, MOVE);

  // A new move inside the band after a stop is carried out, not held.
  (void)axis.actuate(m_nowUs, at(0.5), MOVE);

  EXPECT_GT(m_pwm.calls().back().widthUs, CENTER_US);
}

TEST_F(AxisTest, SetpointVelocityIsFedForwardThroughTheSpeedCurve)
{
  core::Axis axis{CONFIG, m_capture, m_pwm};
  feedback(shaftFor(0.0));
  (void)axis.measure(m_nowUs);

  // No error; 50°/s at the axis is 200°/s at the shaft: (200 − 45) / (710 − 45) = 0.233,
  // a pulse offset of 30 + 0.233 × 190 = 74 µs.
  (void)axis.actuate(m_nowUs, core::Setpoint_t{.positionDeg = 0.0, .velocityDps = 50.0}, MOVE);

  EXPECT_EQ(m_pwm.calls().back().widthUs, CENTER_US + 74);
}

TEST_F(AxisTest, ReversedAxisFeedsForwardBelowCenter)
{
  core::AxisConfig_t config{CONFIG};
  config.reversed = true;
  core::Axis axis{config, m_capture, m_pwm};
  feedback(100.0);
  (void)axis.measure(m_nowUs);

  (void)axis.actuate(m_nowUs, core::Setpoint_t{.positionDeg = 0.0, .velocityDps = 50.0}, MOVE);

  EXPECT_EQ(m_pwm.calls().back().widthUs, CENTER_US - 74);
}

TEST_F(AxisTest, SetpointSlowerThanTheServoIsNotFedForward)
{
  core::Axis axis{CONFIG, m_capture, m_pwm};
  feedback(shaftFor(0.0));
  (void)axis.measure(m_nowUs);

  // 10°/s at the axis is 40°/s at the shaft, below the servo's 45°/s minimum.
  (void)axis.actuate(m_nowUs, core::Setpoint_t{.positionDeg = 0.0, .velocityDps = 10.0}, MOVE);

  EXPECT_EQ(m_pwm.calls().back().widthUs, CENTER_US);
}

TEST_F(AxisTest, MovingSetpointDoesNotHold)
{
  core::Axis axis{HOLD_CONFIG, m_capture, m_pwm};
  feedback(shaftFor(0.0));
  (void)axis.measure(m_nowUs);

  // On target, which holds when the setpoint is still, but the setpoint moves.
  (void)axis.actuate(m_nowUs, core::Setpoint_t{.positionDeg = 0.0, .velocityDps = 50.0}, MOVE);

  EXPECT_EQ(m_pwm.calls().back().widthUs, CENTER_US + 74);
}

TEST_F(AxisTest, BlockedDirectionBlocksTheFeedforward)
{
  core::Axis axis{CONFIG, m_capture, m_pwm};
  feedback(shaftFor(0.0));
  (void)axis.measure(m_nowUs);
  core::Permit_t permit{MOVE};
  permit.allowPositive = false;

  (void)axis.actuate(m_nowUs, core::Setpoint_t{.positionDeg = 0.0, .velocityDps = 50.0}, permit);

  EXPECT_EQ(m_pwm.calls().back().widthUs, CENTER_US);
}
