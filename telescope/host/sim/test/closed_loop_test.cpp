/// @file
/// The firmware's control loop closing its loops on the simulated mount, in simulated time.

#include "core/axis_id.hpp"
#include "core/az_el.hpp"
#include "core/config/default_config.hpp"
#include "core/control/control_loop.hpp"
#include "core/hw/imu_sensor.hpp"
#include "core/link_state.hpp"
#include "core/setpoint/focus_control.hpp"
#include "core/supervisor/safety_supervisor.hpp"
#include "sim/hardware.hpp"
#include "sim/mount.hpp"
#include "sim/scenario.hpp"
#include "sim/time_source.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <numbers>
#include <optional>
#include <string>

namespace
{

/// The control tick period, in µs.
constexpr uint64_t TICK_US{10'000};

/// One second, in µs.
constexpr uint64_t SECOND_US{1'000'000};

/// Inputs from outside the tick: link up, so Manual is kept.
constexpr core::TickInputs_t INPUTS{.link = core::LinkState::CONNECTED};

/// Largest error of a settled go-to, in degrees: the hold band of azimuth and elevation.
constexpr double GO_TO_LIMIT_DEG{core::DEFAULT_CONFIG.control.axes.at(core::AZ).holdBandDeg};

/// True elevation the default mount starts at, in degrees.
constexpr double START_EL_DEG{45.0};

/// Telescope time that a test moves by hand.
class SteppedTime final : public sim::TimeSource
{
public:
  SteppedTime() = default;
  SteppedTime(const SteppedTime&) = delete;
  SteppedTime& operator=(const SteppedTime&) = delete;
  SteppedTime(SteppedTime&&) = delete;
  SteppedTime& operator=(SteppedTime&&) = delete;
  ~SteppedTime() = default;

  [[nodiscard]] uint64_t nowUs() const override { return m_nowUs; }

  /// @param[in] us how far to move the time, in µs.
  void advance(uint64_t us) { m_nowUs += us; }

private:
  uint64_t m_nowUs{}; ///< The time, in µs.
};

/// An IMU that reads the tube level at the starting elevation, timed now.
class StartElevationImu final : public core::ImuSensor
{
public:
  /// @param[in] time the telescope time; must outlive the IMU.
  explicit StartElevationImu(const sim::TimeSource& time) : m_time{time} {}

  [[nodiscard]] std::optional<core::ImuSample_t> read() override
  {
    const double elevationRad{START_EL_DEG * std::numbers::pi / 180.0};
    return core::ImuSample_t{
        .accelG = {.x = std::sin(elevationRad), .y = 0.0, .z = std::cos(elevationRad)},
        .magUT = std::nullopt,
        .atUs = m_time.nowUs()};
  }

private:
  const sim::TimeSource& m_time; ///< Telescope time.
};

/// A control loop on the simulated mount, ticked every 10 ms of simulated time.
class ClosedLoopTest : public ::testing::Test
{
protected:
  /// @param[in] mount the mount the loop runs on.
  explicit ClosedLoopTest(const sim::MountParams_t& mount = sim::defaultScenario().mount)
      : m_mount{mount}
  {
  }

  /// Submit an intent, which must be queued.
  ///
  /// @param[in] body the intent.
  void submit(const core::IntentBody& body)
  {
    ASSERT_TRUE(m_loop.submit({.tag = 1, .body = body}));
  }

  /// Tick until a condition holds or a time has passed.
  ///
  /// @param[in] done the condition, checked after each tick.
  /// @param[in] limitUs the longest to tick, in µs.
  ///
  /// @return the time ticked, in µs, or none if the condition never held.
  std::optional<uint64_t> tickUntil(const std::function<bool()>& done, uint64_t limitUs)
  {
    for (uint64_t elapsedUs{}; elapsedUs < limitUs; elapsedUs += TICK_US)
    {
      m_time.advance(TICK_US);
      (void)m_loop.tick(m_time.nowUs(), INPUTS);
      if (done())
      {
        return elapsedUs + TICK_US;
      }
    }
    return std::nullopt;
  }

  /// Tick for a time.
  ///
  /// @param[in] us how long, in µs.
  void tickFor(uint64_t us)
  {
    (void)tickUntil([] { return false; }, us);
  }

  /// @return the mode after the last tick.
  [[nodiscard]] core::Mode mode() const { return m_loop.snapshot().supervisor.mode; }

  /// @param[in] axis the axis.
  /// @return the axis's true angle now, in degrees.
  [[nodiscard]] double trueDeg(core::AxisId axis)
  {
    return m_mount.truth(m_time.nowUs()).axes.at(core::index(axis)).axisDeg;
  }

  /// Run a manual go-to to completion and check it.
  ///
  /// @param[in] targetDeg the go-to, in firmware axis angles (0 is where each axis started).
  void goToAndCheck(const core::AzEl_t& targetDeg)
  {
    tickFor(SECOND_US / 2); // Let the feedback and IMU settle in Hold.
    submit(core::ManualMoveIntent_t{.target = targetDeg});

    const std::optional<uint64_t> settledUs{
        tickUntil([this] { return !m_loop.snapshot().manual.has_value(); }, 30 * SECOND_US)};
    if (!settledUs)
    {
      FAIL() << "the go-to never settled";
    }
    const double azErrorAtSettleDeg{trueDeg(core::AxisId::AZ) - targetDeg.azDeg};
    const double elErrorAtSettleDeg{trueDeg(core::AxisId::EL) - START_EL_DEG - targetDeg.elDeg};

    // The outputs stop once the go-to settles; let the axes coast to rest.
    tickFor(SECOND_US);
    const double azErrorDeg{trueDeg(core::AxisId::AZ) - targetDeg.azDeg};
    const double elErrorDeg{trueDeg(core::AxisId::EL) - START_EL_DEG - targetDeg.elDeg};
    RecordProperty("settle_ms", std::to_string(*settledUs / 1000));
    RecordProperty("az_error_at_settle_deg", std::to_string(azErrorAtSettleDeg));
    RecordProperty("el_error_at_settle_deg", std::to_string(elErrorAtSettleDeg));
    RecordProperty("az_error_at_rest_deg", std::to_string(azErrorDeg));
    RecordProperty("el_error_at_rest_deg", std::to_string(elErrorDeg));

    EXPECT_LE(std::abs(azErrorDeg), GO_TO_LIMIT_DEG);
    EXPECT_LE(std::abs(elErrorDeg), GO_TO_LIMIT_DEG);
    EXPECT_EQ(m_loop.snapshot().supervisor.faultReason, std::nullopt);
    // A settled go-to leaves the mode Manual with no target; StopManual returns to Hold.
    EXPECT_EQ(mode(), core::Mode::MANUAL);
    submit(core::StopManualIntent_t{});
    tickFor(TICK_US);
    EXPECT_EQ(mode(), core::Mode::HOLD);
  }

  SteppedTime m_time;                                                 ///< Simulated telescope time.
  sim::Mount m_mount;                                                 ///< The simulated mount.
  sim::SimPwmOutput m_azPwm{m_mount, m_time, core::AxisId::AZ};       ///< Az servo.
  sim::SimPwmOutput m_elPwm{m_mount, m_time, core::AxisId::EL};       ///< El servo.
  sim::SimPwmOutput m_focusPwm{m_mount, m_time, core::AxisId::FOCUS}; ///< Focus servo.
  sim::SimPulseCapture m_azCapture{m_mount, m_time, core::AxisId::AZ};       ///< Az feedback.
  sim::SimPulseCapture m_elCapture{m_mount, m_time, core::AxisId::EL};       ///< El feedback.
  sim::SimPulseCapture m_focusCapture{m_mount, m_time, core::AxisId::FOCUS}; ///< Focus feedback.
  /// Elevation low switch.
  sim::SimLimitSwitch m_elLow{m_mount, m_time, core::AxisId::EL, sim::LimitEnd::LOW};
  /// Elevation high switch.
  sim::SimLimitSwitch m_elHigh{m_mount, m_time, core::AxisId::EL, sim::LimitEnd::HIGH};
  /// Focus low switch.
  sim::SimLimitSwitch m_focusLow{m_mount, m_time, core::AxisId::FOCUS, sim::LimitEnd::LOW};
  /// Focus high switch.
  sim::SimLimitSwitch m_focusHigh{m_mount, m_time, core::AxisId::FOCUS, sim::LimitEnd::HIGH};
  StartElevationImu m_imu{m_time}; ///< The tube level at the starting elevation.
  /// The firmware's control loop.
  core::ControlLoop m_loop{core::DEFAULT_CONFIG.control,
                           {.az = {.capture = m_azCapture, .pwm = m_azPwm},
                            .el = {.capture = m_elCapture, .pwm = m_elPwm},
                            .focus = {.capture = m_focusCapture, .pwm = m_focusPwm},
                            .elLow = m_elLow,
                            .elHigh = m_elHigh,
                            .focusLow = m_focusLow,
                            .focusHigh = m_focusHigh,
                            .imu = m_imu}};
};

TEST_F(ClosedLoopTest, AnAzimuthGoToSettlesOnTheTarget)
{
  goToAndCheck({.azDeg = 90.0, .elDeg = 0.0});
}

TEST_F(ClosedLoopTest, AnElevationGoToSettlesOnTheTarget)
{
  goToAndCheck({.azDeg = 0.0, .elDeg = 20.0});
}

TEST_F(ClosedLoopTest, AShortGoToOnBothAxesSettlesOnTheTarget)
{
  goToAndCheck({.azDeg = -10.0, .elDeg = -5.0});
}

TEST_F(ClosedLoopTest, FocusStopsAtItsLowSwitch)
{
  tickFor(SECOND_US / 2);

  submit(core::FocusIntent_t{.move = {.kind = core::FocusMoveKind::GO_TO, .deg = -300.0}});
  tickFor(15 * SECOND_US);

  const sim::AxisTruth_t focus{m_mount.truth(m_time.nowUs()).axes.at(core::FOCUS)};
  EXPECT_TRUE(focus.lowSwitch);
  EXPECT_FALSE(focus.atLowStop);
  EXPECT_LE(focus.axisDeg, -190.0);
  EXPECT_EQ(mode(), core::Mode::HOLD);
  EXPECT_TRUE(m_loop.snapshot().axes.at(core::FOCUS).limitLow);
}

TEST_F(ClosedLoopTest, LostFeedbackFaults)
{
  tickFor(SECOND_US / 2);

  m_mount.setFeedbackLost(m_time.nowUs(), core::AxisId::EL, true);
  tickFor(SECOND_US / 5);

  EXPECT_EQ(mode(), core::Mode::FAULT);
  EXPECT_EQ(
      m_loop.snapshot().supervisor.faultReason,
      (core::FaultReason_t{.kind = core::FaultKind::FEEDBACK_LOST, .axis = core::AxisId::EL}));
}

TEST_F(ClosedLoopTest, AStuckSwitchFaults)
{
  tickFor(SECOND_US / 2);

  m_mount.setSwitchStuck(core::AxisId::FOCUS, sim::LimitEnd::HIGH, true);
  m_mount.setSwitchStuck(core::AxisId::FOCUS, sim::LimitEnd::LOW, true);
  tickFor(TICK_US);

  EXPECT_EQ(mode(), core::Mode::FAULT);
  EXPECT_EQ(m_loop.snapshot().supervisor.faultReason,
            (core::FaultReason_t{.kind = core::FaultKind::LIMIT_SWITCH_STUCK,
                                 .axis = core::AxisId::FOCUS}));
}

/// @return the default mount with loose elevation gears and a tube that sinks at 2°/s whenever its
///         servo is not being turned, even with the center pulse.
sim::MountParams_t saggingMount()
{
  sim::MountParams_t params{sim::defaultScenario().mount};
  sim::AxisParams_t& el{params.axes.at(core::EL)};
  el.gearLoad = sim::GearLoad::LOW;
  el.sagDps = 2.0;
  el.centerHolds = false;
  el.backlashDeg = 0.3;
  return params;
}

/// A control loop on a mount whose tube is not balanced.
class SaggingLoopTest : public ClosedLoopTest
{
protected:
  SaggingLoopTest() : ClosedLoopTest{saggingMount()} {}

  /// @return the elevation as the firmware measures it, after the last tick.
  [[nodiscard]] core::AxisSnapshot_t elevation() const
  {
    return m_loop.snapshot().axes.at(core::EL);
  }
};

TEST_F(SaggingLoopTest, InHoldTheTubeSagsAndTheMeasuredAngleFollows)
{
  tickFor(TICK_US);
  const core::AxisSnapshot_t before{elevation()};
  const double trueBeforeDeg{trueDeg(core::AxisId::EL)};

  tickFor(5 * SECOND_US);

  const core::AxisSnapshot_t after{elevation()};
  const double trueChangeDeg{trueDeg(core::AxisId::EL) - trueBeforeDeg};
  EXPECT_LE(trueChangeDeg, -9.0);
  EXPECT_GE(trueChangeDeg, -11.0);
  EXPECT_NEAR(after.angleDeg - before.angleDeg, trueChangeDeg, 0.2);
  EXPECT_EQ(after.outputUs, std::nullopt);
  EXPECT_EQ(mode(), core::Mode::HOLD);
  EXPECT_EQ(m_loop.snapshot().supervisor.faultReason, std::nullopt);
  EXPECT_EQ(after.epoch, before.epoch);
}

TEST_F(SaggingLoopTest, TrackingCatchesTheSaggingTube)
{
  constexpr std::size_t POINT_COUNT{13};
  tickFor(TICK_US);
  core::TrajectoryAppendIntent_t append{.id = 1, .points = {}, .count = POINT_COUNT};
  for (std::size_t i{}; i < POINT_COUNT; ++i)
  {
    append.points.at(i) = {
        .tUs = m_time.nowUs() + ((i + 1) * SECOND_US), .azDeg = 0.0, .elDeg = 0.0};
  }
  submit(append);
  submit(core::StartTrajectoryIntent_t{});
  tickFor(2 * SECOND_US);

  double largestErrorDeg{};
  bool alwaysTracking{true};
  (void)tickUntil(
      [&]
      {
        const core::AxisSnapshot_t el{elevation()};
        alwaysTracking = alwaysTracking && mode() == core::Mode::TRAJECTORY && el.setpointDeg;
        largestErrorDeg =
            std::max(largestErrorDeg, std::abs(el.angleDeg - el.setpointDeg.value_or(0.0)));
        return false;
      },
      9 * SECOND_US);

  RecordProperty("largest_error_deg", std::to_string(largestErrorDeg));
  EXPECT_TRUE(alwaysTracking);
  EXPECT_LE(largestErrorDeg, 0.6);
  // The tube did sink and was caught: a balanced tube never leaves the setpoint this far.
  EXPECT_GE(largestErrorDeg, 0.3);
}

TEST_F(SaggingLoopTest, ASettledGoToLetsTheTubeSag)
{
  tickFor(SECOND_US / 2);
  submit(core::ManualMoveIntent_t{.target = core::AzEl_t{.azDeg = 0.0, .elDeg = 10.0}});
  ASSERT_TRUE(tickUntil([this] { return !m_loop.snapshot().manual.has_value(); }, 30 * SECOND_US));
  const double settledDeg{trueDeg(core::AxisId::EL)};

  tickFor(3 * SECOND_US);

  EXPECT_LE(trueDeg(core::AxisId::EL), settledDeg - 4.0);
  EXPECT_EQ(mode(), core::Mode::MANUAL);
}

} // namespace
