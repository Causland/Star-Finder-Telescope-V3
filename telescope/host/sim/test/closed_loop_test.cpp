/// @file
/// The firmware's control loop closing its loops on the simulated mount, in simulated time.

#include "core/axis_id.hpp"
#include "core/az_el.hpp"
#include "core/control/control_loop.hpp"
#include "core/hw/imu_sensor.hpp"
#include "core/link_state.hpp"
#include "core/setpoint/focus_control.hpp"
#include "core/supervisor/safety_supervisor.hpp"
#include "sim/hardware.hpp"
#include "sim/mount.hpp"
#include "sim/time_source.hpp"

#include <gtest/gtest.h>

#include <cmath>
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

// The firmware defaults, as in src/main.cpp.

/// Every axis: the bench servo.
constexpr core::AxisConfig_t AXIS_CONFIG{
    .feedback = {.dutyMin = 0.029,
                 .dutyMax = 0.971,
                 .periodMinUs = 950,
                 .periodMaxUs = 1250,
                 .staleTimeoutUs = 60'000,
                 .maxShaftSpeedDps = 900.0},
    .pid = {.kP = 0.01, .kD = 0.0005, .integralLimit = 0.2, .derivativeFilterUs = 20'000},
    .output = {.centerUs = 1506,
               .deadbandUs = 30,
               .maxOffsetUs = 220,
               .minSpeedDps = 45.0,
               .maxSpeedDps = 710.0},
    .gearRatio = 1.0,
    .reversed = false,
    .holdBandDeg = 3.0,
};

/// Shaper settle tolerance: the hold band.
constexpr core::ShaperConfig_t SHAPER_CONFIG{.settleToleranceDeg = AXIS_CONFIG.holdBandDeg};

/// Control loop defaults.
constexpr core::ControlLoopConfig_t CONTROL_CONFIG{
    .supervisor = {.horizonLimitDeg = 10.0,
                   .horizonHysteresisDeg = 2.0,
                   .caps = {{{.maxRateDps = 90.0, .maxAccelDps2 = 180.0},
                             {.maxRateDps = 30.0, .maxAccelDps2 = 60.0},
                             {.maxRateDps = 30.0, .maxAccelDps2 = 60.0}}},
                   .imuImplausibleTimeoutUs = 500'000,
                   .settleTimeoutUs = 5'000'000},
    .imu = {.gravityToleranceG = 0.1, .filterTimeConstantUs = 100'000, .staleTimeoutUs = 200'000},
    .axes = {AXIS_CONFIG, AXIS_CONFIG, AXIS_CONFIG},
    .shapers = {SHAPER_CONFIG, SHAPER_CONFIG, SHAPER_CONFIG},
};

/// Inputs from outside the tick: link up, so Manual is kept.
constexpr core::TickInputs_t INPUTS{.link = core::LinkState::CONNECTED, .otaFailed = false};

/// True elevation the mount starts at, in degrees.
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

/// The simulator's mount, as `mountParams()` in src/main.cpp builds it.
sim::MountParams_t mountParams()
{
  sim::MountParams_t params{};
  sim::AxisParams_t& el{params.axes.at(core::EL)};
  el.startDeg = START_EL_DEG;
  el.low = {.stopDeg = 0.0, .switchDeg = 3.0};
  el.high = {.stopDeg = 93.0, .switchDeg = 90.0};
  sim::AxisParams_t& focus{params.axes.at(core::FOCUS)};
  focus.low = {.stopDeg = -200.0, .switchDeg = -190.0};
  focus.high = {.stopDeg = 200.0, .switchDeg = 190.0};
  return params;
}

/// A control loop on the simulated mount, ticked every 10 ms of simulated time.
class ClosedLoopTest : public ::testing::Test
{
protected:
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

    EXPECT_LE(std::abs(azErrorDeg), AXIS_CONFIG.holdBandDeg);
    EXPECT_LE(std::abs(elErrorDeg), AXIS_CONFIG.holdBandDeg);
    EXPECT_EQ(m_loop.snapshot().supervisor.faultReason, std::nullopt);
    // A settled go-to leaves the mode Manual with no target; StopManual returns to Hold.
    EXPECT_EQ(mode(), core::Mode::MANUAL);
    submit(core::StopManualIntent_t{});
    tickFor(TICK_US);
    EXPECT_EQ(mode(), core::Mode::HOLD);
  }

  SteppedTime m_time;                                                 ///< Simulated telescope time.
  sim::Mount m_mount{mountParams()};                                  ///< The simulated mount.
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
  core::ControlLoop m_loop{CONTROL_CONFIG,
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

} // namespace
