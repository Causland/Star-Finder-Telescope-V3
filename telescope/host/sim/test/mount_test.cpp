/// @file
/// Tests for sim::Mount.

#include "core/axis/shaft_unwrapper.hpp"
#include "core/axis_id.hpp"
#include "core/hw/pulse_capture.hpp"
#include "sim/mount.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <set>

namespace
{

/// The bench servo's feedback calibration, as the firmware defaults have it.
constexpr core::ShaftUnwrapperConfig_t FEEDBACK{.dutyMin = 0.029,
                                                .dutyMax = 0.971,
                                                .periodMinUs = 950,
                                                .periodMaxUs = 1250,
                                                .staleTimeoutUs = 60'000,
                                                .maxShaftSpeedDps = 900.0};

/// One second, in µs.
constexpr uint64_t SECOND_US{1'000'000};

/// One millisecond, in µs.
constexpr uint64_t MS_US{1'000};

/// The default servo lag, in µs.
constexpr uint64_t LAG_US{sim::ServoParams_t{}.lagTimeConstantUs};

/// @return the default mount with servos that reach their speed at once, with no noise or
///         jitter.
sim::MountParams_t idealServos()
{
  sim::MountParams_t params{};
  for (sim::AxisParams_t& axis : params.axes)
  {
    axis.servo.lagTimeConstantUs = 0;
    axis.servo.speedNoiseDps = 0.0;
    axis.servo.feedbackJitterUs = 0;
  }
  return params;
}

/// @return the default mount with no speed noise or feedback jitter, keeping the lag.
sim::MountParams_t quietServos()
{
  sim::MountParams_t params{};
  for (sim::AxisParams_t& axis : params.axes)
  {
    axis.servo.speedNoiseDps = 0.0;
    axis.servo.feedbackJitterUs = 0;
  }
  return params;
}

/// @return the default mount with elevation ends: stops at 0° and 93°, switches at 3° and
///         90°, starting at 45°, no noise or jitter.
sim::MountParams_t elevationEnds()
{
  sim::MountParams_t params{quietServos()};
  sim::AxisParams_t& el{params.axes.at(core::EL)};
  el.startDeg = 45.0;
  el.low = {.stopDeg = 0.0, .switchDeg = 3.0};
  el.high = {.stopDeg = 93.0, .switchDeg = 90.0};
  return params;
}

/// @return the full-speed pulse above center of the default servo, in µs.
uint32_t fullSpeedUpUs()
{
  const sim::ServoParams_t servo{};
  return servo.centerUs + servo.fullSpeedOffsetUs;
}

/// @return the full-speed pulse below center of the default servo, in µs.
uint32_t fullSpeedDownUs()
{
  const sim::ServoParams_t servo{};
  return servo.centerUs - servo.fullSpeedOffsetUs;
}

/// @param[in] backlashDeg the elevation's gear play, in degrees of the axis.
/// @param[in] load the side the elevation's load keeps the gears on.
/// @return `idealServos()` with the elevation geared 6:1 and a 600 °/s servo: at full speed the
///         gear turns 1° every 10 ms.
sim::MountParams_t gearedAxis(double backlashDeg, sim::GearLoad load)
{
  sim::MountParams_t params{idealServos()};
  sim::AxisParams_t& el{params.axes.at(core::EL)};
  el.servo.maxSpeedDps = 600.0;
  el.gearRatio = 6.0;
  el.backlashDeg = backlashDeg;
  el.gearLoad = load;
  return params;
}

/// @param[in] backlashDeg the elevation's gear play, in degrees of the axis.
/// @param[in] load the way the elevation's load pulls.
/// @return `gearedAxis()` starting at 45°, whose load turns an undriven servo at 2°/s of axis.
sim::MountParams_t saggingAxis(double backlashDeg, sim::GearLoad load)
{
  sim::MountParams_t params{gearedAxis(backlashDeg, load)};
  params.axes.at(core::EL).startDeg = 45.0;
  params.axes.at(core::EL).sagDps = 2.0;
  return params;
}

/// @param[in] mount the mount.
/// @param[in] nowUs the time, in µs.
/// @return the elevation's true state at that time.
sim::AxisTruth_t elAt(sim::Mount& mount, uint64_t nowUs)
{
  return mount.truth(nowUs).axes.at(core::EL);
}

/// @param[in] mount the mount.
/// @param[in] nowUs the time, in µs.
/// @return the shaft angle within its turn in the az feedback, decoded as the Feedback 360
///         datasheet gives it: dutyMax is 0° and dutyMin is 360°.
std::optional<double> decodedAzDeg(sim::Mount& mount, uint64_t nowUs)
{
  const std::optional<core::PulseSample_t> sample{mount.feedback(nowUs, core::AxisId::AZ)};
  if (!sample)
  {
    return std::nullopt;
  }
  const double duty{static_cast<double>(sample->highUs) / sample->periodUs};
  return (FEEDBACK.dutyMax - duty) / (FEEDBACK.dutyMax - FEEDBACK.dutyMin) * 360.0;
}

TEST(Mount, FeedbackDecodesToTheStartingShaftAngle)
{
  sim::MountParams_t params{};
  params.axes.at(core::AZ).startShaftDeg = 90.0;
  sim::Mount mount{params};

  const std::optional<double> angleDeg{decodedAzDeg(mount, SECOND_US)};

  if (!angleDeg)
  {
    FAIL() << "no angleDeg";
  }
  EXPECT_NEAR(*angleDeg, 90.0, 0.5);
}

TEST(Mount, NoFeedbackBeforeTheFirstPeriodEnds)
{
  sim::Mount mount{sim::MountParams_t{}};

  EXPECT_EQ(mount.feedback(10, core::AxisId::AZ), std::nullopt);
}

TEST(Mount, APulseAboveCenterTurnsTheFirmwaresAngleUp)
{
  sim::Mount mount{sim::MountParams_t{}};
  core::ShaftUnwrapper unwrapper{FEEDBACK};
  const uint32_t centerUs{sim::ServoParams_t{}.centerUs};
  const uint64_t startUs{SECOND_US / 100};
  (void)unwrapper.update(startUs, mount.feedback(startUs, core::AxisId::AZ));

  mount.setPulseUs(startUs, core::AxisId::AZ, centerUs + 100);
  const uint64_t laterUs{startUs + (SECOND_US / 10)};
  const core::ShaftAngle_t angle{
      unwrapper.update(laterUs, mount.feedback(laterUs, core::AxisId::AZ))};

  ASSERT_TRUE(angle.feedbackOk);
  EXPECT_GT(angle.angleDeg, 0.0);
}

TEST(Mount, APulseInsideTheDeadbandDoesNotTurn)
{
  sim::Mount mount{sim::MountParams_t{}};
  const uint32_t centerUs{sim::ServoParams_t{}.centerUs};

  mount.setPulseUs(0, core::AxisId::AZ, centerUs + 10);

  EXPECT_DOUBLE_EQ(mount.truth(SECOND_US).axes.at(core::AZ).shaftDeg, 0.0);
}

TEST(Mount, GearingScalesTheAxisAngle)
{
  sim::MountParams_t params{idealServos()};
  params.axes.at(core::EL).gearRatio = 4.0;
  params.axes.at(core::EL).startDeg = 30.0;
  sim::Mount mount{params};
  const sim::ServoParams_t servo{params.axes.at(core::EL).servo};

  mount.setPulseUs(0, core::AxisId::EL, servo.centerUs + servo.fullSpeedOffsetUs);
  const sim::AxisTruth_t truth{mount.truth(SECOND_US).axes.at(core::EL)};

  EXPECT_NEAR(truth.axisDeg, 30.0 + (servo.maxSpeedDps / 4.0), 1e-6);
}

TEST(Mount, SpeedFollowsAStepWithTheLag)
{
  sim::Mount mount{quietServos()};
  const double maxDps{sim::ServoParams_t{}.maxSpeedDps};

  mount.setPulseUs(0, core::AxisId::AZ, fullSpeedUpUs());
  const sim::AxisTruth_t truth{mount.truth(LAG_US).axes.at(core::AZ)};

  const double tauSec{static_cast<double>(LAG_US) / SECOND_US};
  EXPECT_NEAR(truth.shaftSpeedDps, maxDps * (1.0 - std::exp(-1.0)), 1e-6);
  EXPECT_NEAR(truth.shaftDeg, maxDps * tauSec * std::exp(-1.0), 1e-6);
}

TEST(Mount, MotionDoesNotDependOnHowOftenTheMountIsRead)
{
  const sim::MountParams_t params{};
  sim::Mount often{params};
  sim::Mount once{params};
  often.setPulseUs(0, core::AxisId::AZ, fullSpeedUpUs() - 100);
  once.setPulseUs(0, core::AxisId::AZ, fullSpeedUpUs() - 100);

  for (uint64_t nowUs{}; nowUs < SECOND_US; nowUs += 777)
  {
    (void)often.truth(nowUs);
  }

  EXPECT_NEAR(often.truth(SECOND_US).axes.at(core::AZ).shaftDeg,
              once.truth(SECOND_US).axes.at(core::AZ).shaftDeg, 1e-6);
}

TEST(Mount, AnUnpoweredServoCoastsToAStop)
{
  sim::Mount mount{quietServos()};
  const double maxDps{sim::ServoParams_t{}.maxSpeedDps};
  mount.setPulseUs(0, core::AxisId::AZ, fullSpeedUpUs());
  const double stoppedAtDeg{mount.truth(SECOND_US).axes.at(core::AZ).shaftDeg};

  mount.stopPulses(SECOND_US, core::AxisId::AZ);
  const sim::AxisTruth_t truth{mount.truth(SECOND_US + (10 * LAG_US)).axes.at(core::AZ)};

  // From full speed the shaft coasts v·τ more.
  EXPECT_NEAR(truth.shaftSpeedDps, 0.0, maxDps * 1e-4);
  EXPECT_NEAR(truth.shaftDeg - stoppedAtDeg, maxDps * static_cast<double>(LAG_US) / SECOND_US,
              0.01);
}

TEST(Mount, SpeedNoiseRepeatsWithTheSameSeed)
{
  const sim::MountParams_t params{};
  sim::Mount first{params};
  sim::Mount second{params};
  first.setPulseUs(0, core::AxisId::AZ, fullSpeedUpUs() - 100);
  second.setPulseUs(0, core::AxisId::AZ, fullSpeedUpUs() - 100);

  EXPECT_DOUBLE_EQ(first.truth(SECOND_US).axes.at(core::AZ).shaftDeg,
                   second.truth(SECOND_US).axes.at(core::AZ).shaftDeg);
}

TEST(Mount, SpeedNoiseChangesWithTheSeed)
{
  sim::MountParams_t params{};
  sim::Mount first{params};
  params.seed = 2;
  sim::Mount second{params};
  first.setPulseUs(0, core::AxisId::AZ, fullSpeedUpUs() - 100);
  second.setPulseUs(0, core::AxisId::AZ, fullSpeedUpUs() - 100);

  EXPECT_NE(first.truth(SECOND_US).axes.at(core::AZ).shaftDeg,
            second.truth(SECOND_US).axes.at(core::AZ).shaftDeg);
}

TEST(Mount, SpeedNoiseStaysWithinItsBound)
{
  sim::MountParams_t params{};
  params.axes.at(core::AZ).servo.lagTimeConstantUs = 0;
  sim::Mount mount{params};
  const sim::ServoParams_t servo{params.axes.at(core::AZ).servo};
  const uint32_t pulseUs{fullSpeedUpUs() - 100};
  const double commandedDps{sim::commandedSpeedDps(servo, pulseUs)};
  mount.setPulseUs(0, core::AxisId::AZ, pulseUs);

  double lowestDps{commandedDps};
  double highestDps{commandedDps};
  for (uint64_t nowUs{MS_US}; nowUs < SECOND_US; nowUs += MS_US)
  {
    const double speedDps{mount.truth(nowUs).axes.at(core::AZ).shaftSpeedDps};
    lowestDps = std::min(lowestDps, speedDps);
    highestDps = std::max(highestDps, speedDps);
  }

  EXPECT_GE(lowestDps, commandedDps - servo.speedNoiseDps);
  EXPECT_LE(highestDps, commandedDps + servo.speedNoiseDps);
  EXPECT_GT(highestDps - lowestDps, servo.speedNoiseDps);
}

TEST(Mount, TheHighSwitchClosesBeforeTheHardStop)
{
  sim::Mount mount{elevationEnds()};
  mount.setPulseUs(0, core::AxisId::EL, sim::ServoParams_t{}.centerUs + 60);

  // About 194 °/s from 45°: the switch at 90° closes about 15 ms before the stop at 93°.
  bool pressedBeforeStop{};
  for (uint64_t nowUs{}; nowUs < 2 * SECOND_US; nowUs += MS_US)
  {
    const sim::AxisTruth_t truth{mount.truth(nowUs).axes.at(core::EL)};
    if (truth.atHighStop)
    {
      break;
    }
    pressedBeforeStop =
        pressedBeforeStop || mount.limitSwitch(nowUs, core::AxisId::EL, sim::LimitEnd::HIGH);
  }

  EXPECT_TRUE(pressedBeforeStop);
}

TEST(Mount, AServoDrivingIntoAHardStopStalls)
{
  sim::Mount mount{elevationEnds()};

  mount.setPulseUs(0, core::AxisId::EL, fullSpeedUpUs());
  const sim::AxisTruth_t truth{mount.truth(SECOND_US).axes.at(core::EL)};

  EXPECT_DOUBLE_EQ(truth.axisDeg, 93.0);
  EXPECT_DOUBLE_EQ(truth.shaftSpeedDps, 0.0);
  EXPECT_TRUE(truth.atHighStop);
  EXPECT_TRUE(truth.highSwitch);
  EXPECT_FALSE(truth.lowSwitch);
  EXPECT_TRUE(mount.limitSwitch(SECOND_US, core::AxisId::EL, sim::LimitEnd::HIGH));
}

TEST(Mount, TheLowSwitchClosesAtTheLowEnd)
{
  sim::Mount mount{elevationEnds()};

  mount.setPulseUs(0, core::AxisId::EL, fullSpeedDownUs());
  const sim::AxisTruth_t truth{mount.truth(SECOND_US).axes.at(core::EL)};

  EXPECT_DOUBLE_EQ(truth.axisDeg, 0.0);
  EXPECT_TRUE(truth.atLowStop);
  EXPECT_TRUE(mount.limitSwitch(SECOND_US, core::AxisId::EL, sim::LimitEnd::LOW));
  EXPECT_FALSE(mount.limitSwitch(SECOND_US, core::AxisId::EL, sim::LimitEnd::HIGH));
}

TEST(Mount, AReversedAxisStopsAtItsAxisAngles)
{
  sim::MountParams_t params{elevationEnds()};
  params.axes.at(core::EL).reversed = true;
  params.axes.at(core::EL).gearRatio = 2.0;
  sim::Mount mount{params};

  // A pulse below center turns a reversed axis up.
  mount.setPulseUs(0, core::AxisId::EL, fullSpeedDownUs());
  const sim::AxisTruth_t truth{mount.truth(SECOND_US).axes.at(core::EL)};

  EXPECT_NEAR(truth.axisDeg, 93.0, 1e-9);
  EXPECT_TRUE(truth.atHighStop);
  EXPECT_TRUE(truth.highSwitch);
}

TEST(Mount, AnAxisLeavesAHardStopWhenDrivenAway)
{
  sim::Mount mount{elevationEnds()};
  mount.setPulseUs(0, core::AxisId::EL, fullSpeedUpUs());

  mount.setPulseUs(SECOND_US, core::AxisId::EL, fullSpeedDownUs());
  const sim::AxisTruth_t truth{mount.truth(SECOND_US + (SECOND_US / 10)).axes.at(core::EL)};

  EXPECT_LT(truth.axisDeg, 90.0);
  EXPECT_FALSE(truth.atHighStop);
  EXPECT_FALSE(truth.highSwitch);
}

TEST(Mount, AStartOutsideTheStopsIsMovedToTheStop)
{
  sim::MountParams_t params{elevationEnds()};
  params.axes.at(core::EL).startDeg = -10.0;
  sim::Mount mount{params};

  EXPECT_DOUBLE_EQ(mount.truth(0).axes.at(core::EL).axisDeg, 0.0);
}

TEST(Mount, AzimuthHasNoSwitches)
{
  sim::Mount mount{elevationEnds()};
  mount.setPulseUs(0, core::AxisId::AZ, fullSpeedUpUs());

  EXPECT_FALSE(mount.limitSwitch(10 * SECOND_US, core::AxisId::AZ, sim::LimitEnd::LOW));
  EXPECT_FALSE(mount.limitSwitch(10 * SECOND_US, core::AxisId::AZ, sim::LimitEnd::HIGH));
}

TEST(Mount, AStuckSwitchReadsItsStuckValue)
{
  sim::Mount mount{elevationEnds()};

  mount.setSwitchStuck(core::AxisId::EL, sim::LimitEnd::LOW, true);

  EXPECT_TRUE(mount.limitSwitch(SECOND_US, core::AxisId::EL, sim::LimitEnd::LOW));
  const sim::AxisTruth_t truth{mount.truth(SECOND_US).axes.at(core::EL)};
  EXPECT_TRUE(truth.lowSwitch);
  EXPECT_EQ(truth.lowSwitchStuck, std::optional<bool>{true});
}

TEST(Mount, AStuckOpenSwitchStaysOpenAtItsEnd)
{
  sim::Mount mount{elevationEnds()};
  mount.setSwitchStuck(core::AxisId::EL, sim::LimitEnd::HIGH, false);

  mount.setPulseUs(0, core::AxisId::EL, fullSpeedUpUs());

  EXPECT_FALSE(mount.limitSwitch(SECOND_US, core::AxisId::EL, sim::LimitEnd::HIGH));
  EXPECT_TRUE(mount.truth(SECOND_US).axes.at(core::EL).atHighStop);
}

TEST(Mount, AFreedSwitchReadsTheAxisAgain)
{
  sim::Mount mount{elevationEnds()};
  mount.setSwitchStuck(core::AxisId::EL, sim::LimitEnd::LOW, true);

  mount.setSwitchStuck(core::AxisId::EL, sim::LimitEnd::LOW, std::nullopt);

  EXPECT_FALSE(mount.limitSwitch(SECOND_US, core::AxisId::EL, sim::LimitEnd::LOW));
}

TEST(Mount, LostFeedbackRepeatsTheLastPeriod)
{
  sim::Mount mount{quietServos()};
  mount.setPulseUs(0, core::AxisId::AZ, fullSpeedUpUs());
  const std::optional<core::PulseSample_t> before{mount.feedback(SECOND_US, core::AxisId::AZ)};

  mount.setFeedbackLost(SECOND_US, core::AxisId::AZ, true);

  EXPECT_EQ(mount.feedback(2 * SECOND_US, core::AxisId::AZ), before);
  EXPECT_TRUE(mount.truth(2 * SECOND_US).axes.at(core::AZ).feedbackLost);
}

TEST(Mount, TheFirmwareSeesLostFeedbackAsStale)
{
  sim::Mount mount{quietServos()};
  core::ShaftUnwrapper unwrapper{FEEDBACK};
  (void)unwrapper.update(SECOND_US, mount.feedback(SECOND_US, core::AxisId::AZ));

  mount.setFeedbackLost(SECOND_US, core::AxisId::AZ, true);
  const uint64_t laterUs{SECOND_US + FEEDBACK.staleTimeoutUs + (2 * MS_US)};
  const core::ShaftAngle_t angle{
      unwrapper.update(laterUs, mount.feedback(laterUs, core::AxisId::AZ))};

  EXPECT_FALSE(angle.feedbackOk);
}

TEST(Mount, RestoredFeedbackGivesNewPeriods)
{
  sim::Mount mount{quietServos()};
  mount.setFeedbackLost(SECOND_US, core::AxisId::AZ, true);
  const std::optional<core::PulseSample_t> lost{mount.feedback(2 * SECOND_US, core::AxisId::AZ)};

  mount.setFeedbackLost(2 * SECOND_US, core::AxisId::AZ, false);
  const std::optional<core::PulseSample_t> restored{
      mount.feedback(2 * SECOND_US, core::AxisId::AZ)};

  if (!lost)
  {
    FAIL() << "no lost";
  }
  if (!restored)
  {
    FAIL() << "no restored";
  }
  EXPECT_GT(restored->atUs, lost->atUs);
  EXPECT_FALSE(mount.truth(2 * SECOND_US).axes.at(core::AZ).feedbackLost);
}

TEST(Mount, FeedbackLostBeforeTheFirstPeriodGivesNothing)
{
  sim::Mount mount{quietServos()};

  mount.setFeedbackLost(10, core::AxisId::AZ, true);

  EXPECT_EQ(mount.feedback(SECOND_US, core::AxisId::AZ), std::nullopt);
}

TEST(Mount, FeedbackJitterStaysWithinOneMicrosecond)
{
  const sim::MountParams_t params{};
  sim::Mount mount{params};
  const uint32_t periodUs{params.axes.at(core::AZ).servo.feedbackPeriodUs};

  std::set<int64_t> errorsUs;
  for (uint64_t nowUs{periodUs}; nowUs < SECOND_US; nowUs += periodUs)
  {
    const std::optional<core::PulseSample_t> sample{mount.feedback(nowUs, core::AxisId::AZ)};
    if (!sample)
    {
      FAIL() << "no sample";
    }
    // At rest at shaft angle 0 the duty cycle is dutyMax.
    const auto idealUs{std::lround(params.axes.at(core::AZ).servo.dutyMax * periodUs)};
    errorsUs.insert(static_cast<int64_t>(sample->highUs) - idealUs);
  }

  EXPECT_EQ(errorsUs, (std::set<int64_t>{-1, 0, 1}));
}

TEST(Mount, EveryReadOfOnePeriodAgrees)
{
  sim::Mount mount{sim::MountParams_t{}};

  const std::optional<core::PulseSample_t> first{mount.feedback(SECOND_US, core::AxisId::AZ)};

  EXPECT_EQ(mount.feedback(SECOND_US + 1, core::AxisId::AZ), first);
}

TEST(Mount, FeedbackPeriodEndsAtTheLatestFallingEdge)
{
  const sim::MountParams_t params{};
  sim::Mount mount{params};
  const uint64_t periodUs{params.axes.at(core::AZ).servo.feedbackPeriodUs};

  const std::optional<core::PulseSample_t> sample{
      mount.feedback((10 * periodUs) + 5, core::AxisId::AZ)};

  if (!sample)
  {
    FAIL() << "no sample";
  }
  EXPECT_EQ(sample->atUs, 10 * periodUs);
}

TEST(Mount, TheAxisWaitsUntilTheGearPlayIsTakenUp)
{
  sim::Mount mount{gearedAxis(1.0, sim::GearLoad::NONE)};

  mount.setPulseUs(0, core::AxisId::EL, fullSpeedUpUs());
  EXPECT_NEAR(elAt(mount, 5 * MS_US).axisDeg, 0.0, 1e-9);
  EXPECT_NEAR(elAt(mount, 10 * MS_US).axisDeg, 0.5, 1e-9);

  mount.setPulseUs(10 * MS_US, core::AxisId::EL, fullSpeedDownUs());
  EXPECT_NEAR(elAt(mount, 20 * MS_US).axisDeg, 0.5, 1e-9);
  EXPECT_NEAR(elAt(mount, 30 * MS_US).axisDeg, -0.5, 1e-9);
}

TEST(Mount, ALoadKeepsTheGearsOnOneSide)
{
  sim::MountParams_t params{gearedAxis(1.0, sim::GearLoad::LOW)};
  params.axes.at(core::EL).startDeg = 10.0;
  sim::Mount mount{params};

  mount.setPulseUs(0, core::AxisId::EL, fullSpeedUpUs());
  EXPECT_NEAR(elAt(mount, 0).axisDeg, 10.0, 1e-9);
  EXPECT_NEAR(elAt(mount, 10 * MS_US).axisDeg, 11.0, 1e-9);

  mount.setPulseUs(10 * MS_US, core::AxisId::EL, fullSpeedDownUs());
  EXPECT_NEAR(elAt(mount, 20 * MS_US).axisDeg, 10.0, 1e-9);
}

TEST(Mount, TheFeedbackDoesNotShowTheGearPlay)
{
  sim::Mount loose{gearedAxis(1.0, sim::GearLoad::NONE)};
  sim::Mount tight{gearedAxis(0.0, sim::GearLoad::NONE)};
  loose.setPulseUs(0, core::AxisId::EL, fullSpeedUpUs());
  tight.setPulseUs(0, core::AxisId::EL, fullSpeedUpUs());

  EXPECT_EQ(loose.feedback(20 * MS_US, core::AxisId::EL),
            tight.feedback(20 * MS_US, core::AxisId::EL));
  EXPECT_NEAR(elAt(tight, 20 * MS_US).axisDeg - elAt(loose, 20 * MS_US).axisDeg, 0.5, 1e-9);
}

TEST(Mount, AReversedAxisHasTheSamePlay)
{
  sim::MountParams_t params{gearedAxis(1.0, sim::GearLoad::NONE)};
  params.axes.at(core::EL).reversed = true;
  sim::Mount mount{params};

  mount.setPulseUs(0, core::AxisId::EL, fullSpeedDownUs());

  EXPECT_NEAR(elAt(mount, 10 * MS_US).axisDeg, 0.5, 1e-9);
}

TEST(Mount, ASwitchFollowsTheAxisNotTheShaft)
{
  sim::MountParams_t params{gearedAxis(2.0, sim::GearLoad::NONE)};
  params.axes.at(core::EL).startDeg = 89.0;
  params.axes.at(core::EL).high.switchDeg = 90.0;
  sim::Mount mount{params};

  mount.setPulseUs(0, core::AxisId::EL, fullSpeedUpUs());

  EXPECT_FALSE(mount.limitSwitch(15 * MS_US, core::AxisId::EL, sim::LimitEnd::HIGH));
  EXPECT_TRUE(mount.limitSwitch(25 * MS_US, core::AxisId::EL, sim::LimitEnd::HIGH));
}

TEST(Mount, AStopHoldsTheAxisWhileTheShaftTakesUpThePlay)
{
  sim::MountParams_t params{gearedAxis(1.0, sim::GearLoad::NONE)};
  params.axes.at(core::EL).startDeg = 1.0;
  params.axes.at(core::EL).low.stopDeg = 0.0;
  sim::Mount mount{params};

  mount.setPulseUs(0, core::AxisId::EL, fullSpeedDownUs());
  const sim::AxisTruth_t truth{elAt(mount, SECOND_US)};

  EXPECT_NEAR(truth.axisDeg, 0.0, 1e-9);
  EXPECT_TRUE(truth.atLowStop);
  EXPECT_NEAR(truth.shaftDeg, -9.0, 1e-9);
  EXPECT_NEAR(truth.shaftSpeedDps, 0.0, 1e-9);
}

TEST(Mount, GearPlayDoesNotDependOnHowOftenTheMountIsRead)
{
  sim::MountParams_t params{};
  params.axes.at(core::EL).gearRatio = 6.0;
  params.axes.at(core::EL).backlashDeg = 0.5;
  sim::Mount often{params};
  sim::Mount once{params};
  const uint64_t turnUs{SECOND_US / 2};

  often.setPulseUs(0, core::AxisId::EL, fullSpeedUpUs());
  once.setPulseUs(0, core::AxisId::EL, fullSpeedUpUs());
  for (uint64_t nowUs{}; nowUs < turnUs; nowUs += 777)
  {
    (void)often.truth(nowUs);
  }
  often.setPulseUs(turnUs, core::AxisId::EL, fullSpeedDownUs());
  once.setPulseUs(turnUs, core::AxisId::EL, fullSpeedDownUs());
  for (uint64_t nowUs{turnUs}; nowUs < SECOND_US; nowUs += 777)
  {
    (void)often.truth(nowUs);
  }

  EXPECT_NEAR(elAt(often, SECOND_US).axisDeg, elAt(once, SECOND_US).axisDeg, 0.01);
  EXPECT_NEAR(elAt(often, SECOND_US).shaftDeg, elAt(once, SECOND_US).shaftDeg, 1e-6);
}

TEST(Mount, ALoadTurnsAnUnpoweredServo)
{
  sim::Mount mount{saggingAxis(0.0, sim::GearLoad::LOW)};

  const sim::AxisTruth_t truth{elAt(mount, SECOND_US)};

  EXPECT_NEAR(truth.axisDeg, 43.0, 0.01);
  EXPECT_NEAR(truth.shaftDeg, -12.0, 0.01);
  EXPECT_EQ(truth.pulseUs, std::nullopt);
  EXPECT_DOUBLE_EQ(truth.commandedSpeedDps, 0.0);
}

TEST(Mount, ALoadCanPullUp)
{
  sim::Mount mount{saggingAxis(0.0, sim::GearLoad::HIGH)};

  EXPECT_NEAR(elAt(mount, SECOND_US).axisDeg, 47.0, 0.01);
}

TEST(Mount, ALoadTurnsAReversedAxisTheSameWay)
{
  sim::MountParams_t params{saggingAxis(0.0, sim::GearLoad::LOW)};
  params.axes.at(core::EL).reversed = true;
  sim::Mount mount{params};

  const sim::AxisTruth_t truth{elAt(mount, SECOND_US)};

  EXPECT_NEAR(truth.axisDeg, 43.0, 0.01);
  EXPECT_NEAR(truth.shaftDeg, 12.0, 0.01);
}

TEST(Mount, ABalancedAxisStaysPut)
{
  sim::Mount mount{saggingAxis(0.0, sim::GearLoad::NONE)};

  const sim::AxisTruth_t truth{elAt(mount, 10 * SECOND_US)};

  EXPECT_NEAR(truth.axisDeg, 45.0, 0.01);
  EXPECT_NEAR(truth.shaftDeg, 0.0, 0.01);
}

TEST(Mount, TheCenterPulseHoldsTheLoad)
{
  sim::Mount mount{saggingAxis(0.0, sim::GearLoad::LOW)};

  mount.setPulseUs(0, core::AxisId::EL, sim::ServoParams_t{}.centerUs);

  EXPECT_NEAR(elAt(mount, SECOND_US).axisDeg, 45.0, 0.01);
}

TEST(Mount, TheCenterPulseMayNotHoldTheLoad)
{
  sim::MountParams_t params{saggingAxis(0.0, sim::GearLoad::LOW)};
  params.axes.at(core::EL).centerHolds = false;
  sim::Mount mount{params};

  mount.setPulseUs(0, core::AxisId::EL, sim::ServoParams_t{}.centerUs);

  EXPECT_NEAR(elAt(mount, SECOND_US).axisDeg, 43.0, 0.01);
}

TEST(Mount, ADrivenServoDoesNotSag)
{
  sim::MountParams_t params{saggingAxis(0.0, sim::GearLoad::LOW)};
  sim::Mount sagging{params};
  params.axes.at(core::EL).sagDps = 0.0;
  sim::Mount held{params};

  sagging.setPulseUs(0, core::AxisId::EL, fullSpeedUpUs());
  held.setPulseUs(0, core::AxisId::EL, fullSpeedUpUs());

  EXPECT_NEAR(elAt(sagging, 100 * MS_US).shaftDeg, elAt(held, 100 * MS_US).shaftDeg, 0.01);
}

TEST(Mount, SagEndsAtTheHardStop)
{
  sim::MountParams_t params{saggingAxis(1.0, sim::GearLoad::LOW)};
  params.axes.at(core::EL).startDeg = 1.0;
  params.axes.at(core::EL).low = {.stopDeg = 0.0, .switchDeg = 3.0};
  sim::Mount mount{params};

  for (const uint64_t atUs : {2 * SECOND_US, 10 * SECOND_US})
  {
    const sim::AxisTruth_t truth{elAt(mount, atUs)};
    EXPECT_NEAR(truth.axisDeg, 0.0, 0.01);
    EXPECT_TRUE(truth.atLowStop);
    EXPECT_TRUE(truth.lowSwitch);
    EXPECT_NEAR(truth.shaftSpeedDps, 0.0, 0.01);
    EXPECT_NEAR(truth.shaftDeg, -6.0, 0.05);
  }
}

} // namespace
