/// @file
/// SafetySupervisor decides the mode, the request results, and one permit per axis.

#include "core/axis_id.hpp"
#include "core/link_state.hpp"
#include "core/permit.hpp"
#include "core/supervisor/safety_supervisor.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <initializer_list>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

using core::AxisId;
using core::FaultKind;
using core::FaultReason_t;
using core::LinkState;
using core::Mode;
using core::Permit_t;
using core::RejectReason;
using core::SupervisorOutputs_t;
using core::SupervisorRequest;

namespace
{

constexpr uint64_t TICK_US{10'000};
constexpr double HORIZON_DEG{10.0};
constexpr double HYSTERESIS_DEG{2.0};
constexpr uint64_t IMU_TIMEOUT_US{500'000};
constexpr uint64_t SETTLE_TIMEOUT_US{2'000'000};

constexpr core::SupervisorConfig_t CONFIG{
    .horizonLimitDeg = HORIZON_DEG,
    .horizonHysteresisDeg = HYSTERESIS_DEG,
    .caps = {{{.maxRateDps = 1.0, .maxAccelDps2 = 2.0},
              {.maxRateDps = 3.0, .maxAccelDps2 = 4.0},
              {.maxRateDps = 5.0, .maxAccelDps2 = 6.0}}},
    .imuImplausibleTimeoutUs = IMU_TIMEOUT_US,
    .settleTimeoutUs = SETTLE_TIMEOUT_US,
};

/// The permit for an axis allowed to move both ways within `caps`.
///
/// @param[in] axis the axis whose caps to use.
///
/// @return the permit.
Permit_t moving(AxisId axis)
{
  const core::AxisCaps_t& caps{CONFIG.caps.at(core::index(axis))};
  return {.outputsOff = false,
          .allowPositive = true,
          .allowNegative = true,
          .maxRateDps = caps.maxRateDps,
          .maxAccelDps2 = caps.maxAccelDps2};
}

/// Compare permits field by field, reporting which axis differs.
///
/// @param[in] actual the permit under test.
/// @param[in] expected the permit wanted.
void expectPermit(const Permit_t& actual, const Permit_t& expected)
{
  EXPECT_EQ(actual.outputsOff, expected.outputsOff);
  EXPECT_EQ(actual.allowPositive, expected.allowPositive);
  EXPECT_EQ(actual.allowNegative, expected.allowNegative);
  EXPECT_DOUBLE_EQ(actual.maxRateDps, expected.maxRateDps);
  EXPECT_DOUBLE_EQ(actual.maxAccelDps2, expected.maxAccelDps2);
}

/// A name for a mode, for test names.
///
/// @param[in] mode the mode.
///
/// @return its name.
std::string toString(Mode mode)
{
  switch (mode)
  {
  case Mode::HOLD:
    return "Hold";
  case Mode::MANUAL:
    return "Manual";
  case Mode::TRAJECTORY:
    return "Trajectory";
  case Mode::FAULT:
    return "Fault";
  case Mode::UPDATING:
    return "Updating";
  }
  return "?";
}

/// A name for a request, for test names.
///
/// @param[in] request the request.
///
/// @return its name.
std::string toString(SupervisorRequest request)
{
  switch (request)
  {
  case SupervisorRequest::START_TRAJECTORY:
    return "StartTrajectory";
  case SupervisorRequest::ABORT_TRAJECTORY:
    return "AbortTrajectory";
  case SupervisorRequest::ENTER_MANUAL:
    return "EnterManual";
  case SupervisorRequest::STOP_MANUAL:
    return "StopManual";
  case SupervisorRequest::CLEAR_FAULT:
    return "ClearFault";
  case SupervisorRequest::BEGIN_UPDATE:
    return "BeginUpdate";
  case SupervisorRequest::CONFIG_SAVE:
    return "ConfigSave";
  case SupervisorRequest::FOCUS_MOVE:
    return "FocusMove";
  }
  return "?";
}

/// A supervisor, its inputs, and a clock.
class SafetySupervisorTest : public ::testing::Test
{
protected:
  SafetySupervisorTest()
  {
    m_inputs.feedbackOk = {true, true, true};
    m_inputs.tubeElevationDeg = 45.0;
    m_inputs.imuPlausible = true;
    m_inputs.link = LinkState::CONNECTED;
    m_inputs.trajectoryBufferEmpty = false;
  }

  /// Step the supervisor at the current time with `requests`, then advance one tick.
  ///
  /// @param[in] requests the requests to decide, in queue order.
  ///
  /// @return the step's outputs.
  SupervisorOutputs_t step(std::initializer_list<SupervisorRequest> requests = {})
  {
    const std::vector<SupervisorRequest> held{requests};
    m_inputs.requests = held;
    const SupervisorOutputs_t out{m_supervisor.step(m_nowUs, m_inputs)};
    m_inputs.requests = {};
    m_nowUs += TICK_US;
    return out;
  }

  /// Bring the supervisor from Hold to `mode` with idle inputs.
  ///
  /// @param[in] mode the mode to reach.
  void enter(Mode mode)
  {
    switch (mode)
    {
    case Mode::HOLD:
      break;
    case Mode::MANUAL:
      (void)step({SupervisorRequest::ENTER_MANUAL});
      break;
    case Mode::TRAJECTORY:
      (void)step({SupervisorRequest::START_TRAJECTORY});
      break;
    case Mode::FAULT:
      m_inputs.feedbackOk.at(core::AZ) = false;
      (void)step();
      m_inputs.feedbackOk.at(core::AZ) = true;
      break;
    case Mode::UPDATING:
      (void)step({SupervisorRequest::BEGIN_UPDATE});
      m_inputs.updateActive = true;
      break;
    }
    ASSERT_EQ(step().mode, mode);
  }

  /// The limit switches of one axis.
  ///
  /// @param[in] axis the axis.
  ///
  /// @return its switches, for writing.
  core::LimitSwitches_t& limits(AxisId axis) { return m_inputs.limits.at(core::index(axis)); }

  core::SafetySupervisor m_supervisor{CONFIG}; ///< The supervisor under test.
  core::SupervisorInputs m_inputs;             ///< Inputs for the next step.
  uint64_t m_nowUs{1'000'000};                 ///< Current telescope time, in µs.
};

// --- Boot ---------------------------------------------------------------------------------

TEST_F(SafetySupervisorTest, BootsInHoldWithAzElOffAndFocusFree)
{
  const SupervisorOutputs_t out{step()};

  EXPECT_EQ(out.mode, Mode::HOLD);
  EXPECT_FALSE(out.faultReason);
  expectPermit(out.permits.at(core::AZ), Permit_t{});
  expectPermit(out.permits.at(core::EL), Permit_t{});
  expectPermit(out.permits.at(core::FOCUS), moving(AxisId::FOCUS));
  EXPECT_FALSE(out.clearTrajectory);
  EXPECT_FALSE(out.clearFocus);
  EXPECT_EQ(out.resultCount, 0U);
}

// --- Transitions and gates: one row per (mode, request) -----------------------------------

/// One request decided in one mode, with the guards passing (buffer not empty, no focus
/// target, no fault condition).
struct Row_t
{
  Mode from{};                          ///< Mode before the request.
  SupervisorRequest request{};          ///< The request.
  Mode to{};                            ///< Mode after the request.
  std::optional<RejectReason> rejected; ///< Refusal reason, or none if accepted.
  bool clearTrajectory{};               ///< Expected clear flag.
  bool clearFocus{};                    ///< Expected clear flag.
};

/// The spec's transition and gate tables, completed with `WRONG_MODE` for every request not
/// listed in a mode.
const std::vector<Row_t> ROWS{
    // Hold
    {Mode::HOLD, SupervisorRequest::START_TRAJECTORY, Mode::TRAJECTORY, {}, false, false},
    {Mode::HOLD, SupervisorRequest::ABORT_TRAJECTORY, Mode::HOLD, {}, true, false},
    {Mode::HOLD, SupervisorRequest::ENTER_MANUAL, Mode::MANUAL, {}, false, false},
    {Mode::HOLD, SupervisorRequest::STOP_MANUAL, Mode::HOLD, RejectReason::WRONG_MODE, false,
     false},
    {Mode::HOLD, SupervisorRequest::CLEAR_FAULT, Mode::HOLD, RejectReason::NOT_IN_FAULT, false,
     false},
    {Mode::HOLD, SupervisorRequest::BEGIN_UPDATE, Mode::UPDATING, {}, true, true},
    {Mode::HOLD, SupervisorRequest::CONFIG_SAVE, Mode::HOLD, {}, false, false},
    {Mode::HOLD, SupervisorRequest::FOCUS_MOVE, Mode::HOLD, {}, false, false},
    // Manual
    {Mode::MANUAL, SupervisorRequest::START_TRAJECTORY, Mode::TRAJECTORY, {}, false, false},
    {Mode::MANUAL, SupervisorRequest::ABORT_TRAJECTORY, Mode::MANUAL, {}, true, false},
    {Mode::MANUAL, SupervisorRequest::ENTER_MANUAL, Mode::MANUAL, {}, false, false},
    {Mode::MANUAL, SupervisorRequest::STOP_MANUAL, Mode::HOLD, {}, false, false},
    {Mode::MANUAL, SupervisorRequest::CLEAR_FAULT, Mode::MANUAL, RejectReason::NOT_IN_FAULT, false,
     false},
    {Mode::MANUAL, SupervisorRequest::BEGIN_UPDATE, Mode::MANUAL, RejectReason::STOP_MOTION_FIRST,
     false, false},
    {Mode::MANUAL, SupervisorRequest::CONFIG_SAVE, Mode::MANUAL, RejectReason::AXES_MOVING, false,
     false},
    {Mode::MANUAL, SupervisorRequest::FOCUS_MOVE, Mode::MANUAL, {}, false, false},
    // Trajectory
    {Mode::TRAJECTORY, SupervisorRequest::START_TRAJECTORY, Mode::TRAJECTORY,
     RejectReason::WRONG_MODE, false, false},
    {Mode::TRAJECTORY, SupervisorRequest::ABORT_TRAJECTORY, Mode::HOLD, {}, true, false},
    {Mode::TRAJECTORY, SupervisorRequest::ENTER_MANUAL, Mode::TRAJECTORY,
     RejectReason::ABORT_TRAJECTORY_FIRST, false, false},
    {Mode::TRAJECTORY, SupervisorRequest::STOP_MANUAL, Mode::TRAJECTORY, RejectReason::WRONG_MODE,
     false, false},
    {Mode::TRAJECTORY, SupervisorRequest::CLEAR_FAULT, Mode::TRAJECTORY, RejectReason::NOT_IN_FAULT,
     false, false},
    {Mode::TRAJECTORY, SupervisorRequest::BEGIN_UPDATE, Mode::TRAJECTORY,
     RejectReason::STOP_MOTION_FIRST, false, false},
    {Mode::TRAJECTORY, SupervisorRequest::CONFIG_SAVE, Mode::TRAJECTORY, RejectReason::AXES_MOVING,
     false, false},
    {Mode::TRAJECTORY, SupervisorRequest::FOCUS_MOVE, Mode::TRAJECTORY, {}, false, false},
    // Fault
    {Mode::FAULT, SupervisorRequest::START_TRAJECTORY, Mode::FAULT, RejectReason::WRONG_MODE, false,
     false},
    {Mode::FAULT, SupervisorRequest::ABORT_TRAJECTORY, Mode::FAULT, {}, true, false},
    {Mode::FAULT, SupervisorRequest::ENTER_MANUAL, Mode::FAULT, RejectReason::WRONG_MODE, false,
     false},
    {Mode::FAULT, SupervisorRequest::STOP_MANUAL, Mode::FAULT, RejectReason::WRONG_MODE, false,
     false},
    {Mode::FAULT, SupervisorRequest::CLEAR_FAULT, Mode::HOLD, {}, false, false},
    {Mode::FAULT, SupervisorRequest::BEGIN_UPDATE, Mode::FAULT, RejectReason::CLEAR_FAULT_FIRST,
     false, false},
    {Mode::FAULT, SupervisorRequest::CONFIG_SAVE, Mode::FAULT, {}, false, false},
    {Mode::FAULT, SupervisorRequest::FOCUS_MOVE, Mode::FAULT, RejectReason::WRONG_MODE, false,
     false},
    // Updating
    {Mode::UPDATING, SupervisorRequest::START_TRAJECTORY, Mode::UPDATING, RejectReason::WRONG_MODE,
     false, false},
    {Mode::UPDATING, SupervisorRequest::ABORT_TRAJECTORY, Mode::UPDATING, {}, true, false},
    {Mode::UPDATING, SupervisorRequest::ENTER_MANUAL, Mode::UPDATING, RejectReason::WRONG_MODE,
     false, false},
    {Mode::UPDATING, SupervisorRequest::STOP_MANUAL, Mode::UPDATING, RejectReason::WRONG_MODE,
     false, false},
    {Mode::UPDATING, SupervisorRequest::CLEAR_FAULT, Mode::UPDATING, RejectReason::WRONG_MODE,
     false, false},
    {Mode::UPDATING, SupervisorRequest::BEGIN_UPDATE, Mode::UPDATING, RejectReason::WRONG_MODE,
     false, false},
    {Mode::UPDATING, SupervisorRequest::CONFIG_SAVE, Mode::UPDATING, RejectReason::WRONG_MODE,
     false, false},
    {Mode::UPDATING, SupervisorRequest::FOCUS_MOVE, Mode::UPDATING, RejectReason::WRONG_MODE, false,
     false},
};

/// One row of the transition and gate tables.
class SafetySupervisorTableTest : public SafetySupervisorTest,
                                  public ::testing::WithParamInterface<Row_t>
{
};

TEST_P(SafetySupervisorTableTest, DecidesRequest)
{
  const Row_t& row{GetParam()};
  enter(row.from);

  const SupervisorOutputs_t out{step({row.request})};

  EXPECT_EQ(out.mode, row.to);
  ASSERT_EQ(out.resultCount, 1U);
  if (row.rejected)
  {
    ASSERT_FALSE(out.results.at(0));
    EXPECT_EQ(out.results.at(0).error(), *row.rejected);
  }
  else
  {
    EXPECT_TRUE(out.results.at(0));
  }
  EXPECT_EQ(out.clearTrajectory, row.clearTrajectory);
  EXPECT_EQ(out.clearFocus, row.clearFocus);
}

INSTANTIATE_TEST_SUITE_P(EveryModeAndRequest, SafetySupervisorTableTest, ::testing::ValuesIn(ROWS),
                         [](const ::testing::TestParamInfo<Row_t>& info)
                         { return toString(info.param.from) + toString(info.param.request); });

// --- Guards -------------------------------------------------------------------------------

TEST_F(SafetySupervisorTest, StartTrajectoryWithEmptyBufferIsRefusedInHold)
{
  m_inputs.trajectoryBufferEmpty = true;

  const SupervisorOutputs_t out{step({SupervisorRequest::START_TRAJECTORY})};

  EXPECT_EQ(out.mode, Mode::HOLD);
  EXPECT_EQ(out.results.at(0).error(), RejectReason::TRAJECTORY_EMPTY);
}

TEST_F(SafetySupervisorTest, StartTrajectoryAfterAnAbortInTheSameStepIsRefused)
{
  const SupervisorOutputs_t out{
      step({SupervisorRequest::ABORT_TRAJECTORY, SupervisorRequest::START_TRAJECTORY})};

  EXPECT_EQ(out.mode, Mode::HOLD);
  EXPECT_TRUE(out.clearTrajectory);
  EXPECT_EQ(out.results.at(1), std::unexpected{RejectReason::TRAJECTORY_EMPTY});
}

TEST_F(SafetySupervisorTest, StartTrajectoryInTheStepTheLastOneEndsIsRefused)
{
  enter(Mode::TRAJECTORY);
  m_inputs.trajectoryEndReached = true;
  m_inputs.azSettled = true;
  m_inputs.elSettled = true;

  const SupervisorOutputs_t out{step({SupervisorRequest::START_TRAJECTORY})};

  EXPECT_EQ(out.mode, Mode::HOLD);
  EXPECT_EQ(out.results.at(0), std::unexpected{RejectReason::TRAJECTORY_EMPTY});
}

TEST_F(SafetySupervisorTest, StartTrajectoryWithEmptyBufferIsRefusedInManual)
{
  enter(Mode::MANUAL);
  m_inputs.trajectoryBufferEmpty = true;

  const SupervisorOutputs_t out{step({SupervisorRequest::START_TRAJECTORY})};

  EXPECT_EQ(out.mode, Mode::MANUAL);
  EXPECT_EQ(out.results.at(0).error(), RejectReason::TRAJECTORY_EMPTY);
}

TEST_F(SafetySupervisorTest, ConfigSaveIsRefusedInHoldWhileFocusTargetActive)
{
  m_inputs.focusTargetActive = true;

  const SupervisorOutputs_t out{step({SupervisorRequest::CONFIG_SAVE})};

  EXPECT_EQ(out.mode, Mode::HOLD);
  EXPECT_EQ(out.results.at(0).error(), RejectReason::AXES_MOVING);
}

TEST_F(SafetySupervisorTest, ConfigSaveIsRefusedInFaultWhileFocusTargetActive)
{
  enter(Mode::FAULT);
  m_inputs.focusTargetActive = true;

  const SupervisorOutputs_t out{step({SupervisorRequest::CONFIG_SAVE})};

  EXPECT_EQ(out.results.at(0).error(), RejectReason::AXES_MOVING);
}

TEST_F(SafetySupervisorTest, RequestsAreDecidedInQueueOrder)
{
  const SupervisorOutputs_t out{
      step({SupervisorRequest::ENTER_MANUAL, SupervisorRequest::START_TRAJECTORY,
            SupervisorRequest::ENTER_MANUAL})};

  EXPECT_EQ(out.mode, Mode::TRAJECTORY);
  ASSERT_EQ(out.resultCount, 3U);
  EXPECT_TRUE(out.results.at(0));
  EXPECT_TRUE(out.results.at(1));
  EXPECT_EQ(out.results.at(2).error(), RejectReason::ABORT_TRAJECTORY_FIRST);
}

// --- Permits ------------------------------------------------------------------------------

TEST_F(SafetySupervisorTest, ManualAndTrajectoryPermitEveryAxisWithItsCaps)
{
  for (const Mode mode : {Mode::MANUAL, Mode::TRAJECTORY})
  {
    SCOPED_TRACE(toString(mode));
    m_supervisor = core::SafetySupervisor{CONFIG};
    enter(mode);

    const SupervisorOutputs_t out{step()};

    expectPermit(out.permits.at(core::AZ), moving(AxisId::AZ));
    expectPermit(out.permits.at(core::EL), moving(AxisId::EL));
    expectPermit(out.permits.at(core::FOCUS), moving(AxisId::FOCUS));
  }
}

TEST_F(SafetySupervisorTest, FaultAndUpdatingTurnEveryOutputOff)
{
  for (const Mode mode : {Mode::FAULT, Mode::UPDATING})
  {
    SCOPED_TRACE(toString(mode));
    m_supervisor = core::SafetySupervisor{CONFIG};
    enter(mode);

    const SupervisorOutputs_t out{step()};

    for (const Permit_t& permit : out.permits)
    {
      expectPermit(permit, Permit_t{});
    }
  }
}

TEST_F(SafetySupervisorTest, LowSwitchBlocksNegativeOnElAndFocus)
{
  enter(Mode::MANUAL);
  limits(AxisId::EL).low = true;
  limits(AxisId::FOCUS).low = true;

  const SupervisorOutputs_t out{step()};

  for (const AxisId axis : {AxisId::EL, AxisId::FOCUS})
  {
    const Permit_t& permit{out.permits.at(core::index(axis))};
    EXPECT_FALSE(permit.allowNegative);
    EXPECT_TRUE(permit.allowPositive);
    EXPECT_FALSE(permit.outputsOff);
  }
}

TEST_F(SafetySupervisorTest, HighSwitchBlocksPositiveOnElAndFocus)
{
  enter(Mode::MANUAL);
  limits(AxisId::EL).high = true;
  limits(AxisId::FOCUS).high = true;

  const SupervisorOutputs_t out{step()};

  for (const AxisId axis : {AxisId::EL, AxisId::FOCUS})
  {
    const Permit_t& permit{out.permits.at(core::index(axis))};
    EXPECT_FALSE(permit.allowPositive);
    EXPECT_TRUE(permit.allowNegative);
    EXPECT_FALSE(permit.outputsOff);
  }
}

TEST_F(SafetySupervisorTest, SwitchGatesFocusInHold)
{
  limits(AxisId::FOCUS).high = true;

  const SupervisorOutputs_t out{step()};

  const Permit_t& focus{out.permits.at(core::FOCUS)};
  EXPECT_FALSE(focus.allowPositive);
  EXPECT_TRUE(focus.allowNegative);
}

// --- Horizon rule -------------------------------------------------------------------------

TEST_F(SafetySupervisorTest, HorizonBlocksDownwardElevationAtTheLimit)
{
  enter(Mode::MANUAL);
  m_inputs.tubeElevationDeg = HORIZON_DEG;

  const SupervisorOutputs_t out{step()};

  const Permit_t& el{out.permits.at(core::EL)};
  EXPECT_FALSE(el.allowNegative);
  EXPECT_TRUE(el.allowPositive);
  EXPECT_TRUE(out.horizonLimited);
  expectPermit(out.permits.at(core::AZ), moving(AxisId::AZ));
}

TEST_F(SafetySupervisorTest, HorizonDoesNotBlockInsideTheBandBeforeReachingTheLimit)
{
  enter(Mode::MANUAL);
  m_inputs.tubeElevationDeg = HORIZON_DEG + 0.1;

  const SupervisorOutputs_t out{step()};

  EXPECT_TRUE(out.permits.at(core::EL).allowNegative);
  EXPECT_FALSE(out.horizonLimited);
}

TEST_F(SafetySupervisorTest, HorizonStaysBlockedInsideTheBandAndClearsAboveIt)
{
  enter(Mode::MANUAL);
  m_inputs.tubeElevationDeg = HORIZON_DEG;
  (void)step();

  // Limit 10°, band 2°: blocked up to and including 12°, released above it.
  m_inputs.tubeElevationDeg = HORIZON_DEG + HYSTERESIS_DEG;
  EXPECT_FALSE(step().permits.at(core::EL).allowNegative);

  m_inputs.tubeElevationDeg = HORIZON_DEG + HYSTERESIS_DEG + 0.1;
  const SupervisorOutputs_t out{step()};
  EXPECT_TRUE(out.permits.at(core::EL).allowNegative);
  EXPECT_FALSE(out.horizonLimited);
}

TEST_F(SafetySupervisorTest, ImplausibleImuBlocksDownwardElevationFromTheFirstTick)
{
  enter(Mode::MANUAL);
  m_inputs.imuPlausible = false;

  const SupervisorOutputs_t out{step()};

  EXPECT_EQ(out.mode, Mode::MANUAL);
  EXPECT_FALSE(out.permits.at(core::EL).allowNegative);
  EXPECT_TRUE(out.permits.at(core::EL).allowPositive);
  EXPECT_TRUE(out.horizonLimited);
  expectPermit(out.permits.at(core::AZ), moving(AxisId::AZ));
}

// --- Fault conditions ---------------------------------------------------------------------

/// A fault condition to set on the inputs, and the reason it latches.
struct FaultCase
{
  const char* name{};                              ///< Test name suffix.
  void (*cause)(core::SupervisorInputs& inputs){}; ///< Makes the condition active.
  FaultReason_t reason;                            ///< The reason it latches.
};

/// Every fault condition except the IMU timeout, which needs time to pass.
const std::vector<FaultCase> FAULT_CASES{
    {"FeedbackLostAz",
     [](core::SupervisorInputs& in) { in.feedbackOk.at(0) = false; },
     {.kind = FaultKind::FEEDBACK_LOST, .axis = AxisId::AZ}},
    {"FeedbackLostEl",
     [](core::SupervisorInputs& in) { in.feedbackOk.at(1) = false; },
     {.kind = FaultKind::FEEDBACK_LOST, .axis = AxisId::EL}},
    {"FeedbackLostFocus",
     [](core::SupervisorInputs& in) { in.feedbackOk.at(2) = false; },
     {.kind = FaultKind::FEEDBACK_LOST, .axis = AxisId::FOCUS}},
    {"LimitSwitchStuckEl",
     [](core::SupervisorInputs& in) { in.limits.at(1) = {.low = true, .high = true}; },
     {.kind = FaultKind::LIMIT_SWITCH_STUCK, .axis = AxisId::EL}},
    {"LimitSwitchStuckFocus",
     [](core::SupervisorInputs& in) { in.limits.at(2) = {.low = true, .high = true}; },
     {.kind = FaultKind::LIMIT_SWITCH_STUCK, .axis = AxisId::FOCUS}},
};

/// One fault condition arising in one mode.
class SafetySupervisorFaultTest : public SafetySupervisorTest,
                                  public ::testing::WithParamInterface<std::tuple<Mode, FaultCase>>
{
};

TEST_P(SafetySupervisorFaultTest, EntersFaultAndStopsEverything)
{
  const auto& [mode, fault]{GetParam()};
  enter(mode);
  fault.cause(m_inputs);

  const SupervisorOutputs_t out{step()};

  EXPECT_EQ(out.mode, Mode::FAULT);
  EXPECT_EQ(out.faultReason, fault.reason);
  EXPECT_TRUE(out.clearTrajectory);
  EXPECT_TRUE(out.clearFocus);
  for (const Permit_t& permit : out.permits)
  {
    expectPermit(permit, Permit_t{});
  }
}

INSTANTIATE_TEST_SUITE_P(
    EveryConditionFromEveryMovingMode, SafetySupervisorFaultTest,
    ::testing::Combine(::testing::Values(Mode::HOLD, Mode::MANUAL, Mode::TRAJECTORY),
                       ::testing::ValuesIn(FAULT_CASES)),
    [](const ::testing::TestParamInfo<std::tuple<Mode, FaultCase>>& info)
    { return toString(std::get<0>(info.param)) + std::get<1>(info.param).name; });

TEST_F(SafetySupervisorTest, UpdatingIgnoresFaultConditions)
{
  enter(Mode::UPDATING);
  for (const FaultCase& fault : FAULT_CASES)
  {
    fault.cause(m_inputs);
  }

  EXPECT_EQ(step().mode, Mode::UPDATING);
}

TEST_F(SafetySupervisorTest, ImuImplausibleIsAFaultOnlyAfterTheTimeout)
{
  enter(Mode::MANUAL);
  m_inputs.imuPlausible = false;
  const uint64_t startUs{m_nowUs};
  (void)step();

  m_nowUs = startUs + IMU_TIMEOUT_US;
  EXPECT_EQ(step().mode, Mode::MANUAL);

  m_nowUs = startUs + IMU_TIMEOUT_US + 1;
  const SupervisorOutputs_t out{step()};
  EXPECT_EQ(out.mode, Mode::FAULT);
  EXPECT_EQ(out.faultReason,
            (FaultReason_t{.kind = FaultKind::IMU_IMPLAUSIBLE, .axis = std::nullopt}));
}

TEST_F(SafetySupervisorTest, PlausibleImuRestartsTheTimeout)
{
  enter(Mode::MANUAL);
  const uint64_t startUs{m_nowUs};
  m_inputs.imuPlausible = false;
  (void)step();
  m_inputs.imuPlausible = true;
  (void)step();
  m_inputs.imuPlausible = false;

  m_nowUs = startUs + IMU_TIMEOUT_US + 1;
  EXPECT_EQ(step().mode, Mode::MANUAL);
}

TEST_F(SafetySupervisorTest, SimultaneousFaultsLatchInSpecOrder)
{
  // Feedback lost on el and focus, and el switch stuck: el feedback comes first.
  m_inputs.feedbackOk.at(core::FOCUS) = false;
  m_inputs.feedbackOk.at(core::EL) = false;
  limits(AxisId::EL) = {.low = true, .high = true};

  EXPECT_EQ(step().faultReason,
            (FaultReason_t{.kind = FaultKind::FEEDBACK_LOST, .axis = AxisId::EL}));
}

TEST_F(SafetySupervisorTest, ImuImplausibleLatchesBeforeLimitSwitchStuck)
{
  m_inputs.imuPlausible = false;
  (void)step();
  m_nowUs += IMU_TIMEOUT_US;
  limits(AxisId::FOCUS) = {.low = true, .high = true};

  EXPECT_EQ(step().faultReason,
            (FaultReason_t{.kind = FaultKind::IMU_IMPLAUSIBLE, .axis = std::nullopt}));
}

TEST_F(SafetySupervisorTest, FirstFaultReasonIsKeptWhenAnotherCauseFollows)
{
  m_inputs.feedbackOk.at(core::AZ) = false;
  (void)step();
  m_inputs.feedbackOk.at(core::AZ) = true;
  limits(AxisId::EL) = {.low = true, .high = true};

  EXPECT_EQ(step().faultReason,
            (FaultReason_t{.kind = FaultKind::FEEDBACK_LOST, .axis = AxisId::AZ}));
}

TEST_F(SafetySupervisorTest, ClearFaultIsRefusedWhileTheCauseIsActive)
{
  m_inputs.feedbackOk.at(core::AZ) = false;
  (void)step();

  const SupervisorOutputs_t out{step({SupervisorRequest::CLEAR_FAULT})};

  EXPECT_EQ(out.mode, Mode::FAULT);
  EXPECT_EQ(out.results.at(0).error(), RejectReason::FAULT_ACTIVE);
  EXPECT_EQ(out.faultReason, (FaultReason_t{.kind = FaultKind::FEEDBACK_LOST, .axis = AxisId::AZ}));
}

TEST_F(SafetySupervisorTest, RefusedClearFaultReportsTheCauseActiveNow)
{
  m_inputs.feedbackOk.at(core::AZ) = false;
  (void)step();
  m_inputs.feedbackOk.at(core::AZ) = true;
  limits(AxisId::FOCUS) = {.low = true, .high = true};

  const SupervisorOutputs_t out{step({SupervisorRequest::CLEAR_FAULT})};

  EXPECT_EQ(out.results.at(0).error(), RejectReason::FAULT_ACTIVE);
  EXPECT_EQ(out.faultReason,
            (FaultReason_t{.kind = FaultKind::LIMIT_SWITCH_STUCK, .axis = AxisId::FOCUS}));
}

TEST_F(SafetySupervisorTest, ClearFaultWithNoCauseReturnsToHoldInTheSameStep)
{
  enter(Mode::FAULT);

  const SupervisorOutputs_t out{
      step({SupervisorRequest::CLEAR_FAULT, SupervisorRequest::ENTER_MANUAL})};

  EXPECT_TRUE(out.results.at(0));
  EXPECT_TRUE(out.results.at(1));
  EXPECT_EQ(out.mode, Mode::MANUAL);
  EXPECT_FALSE(out.faultReason);
}

TEST_F(SafetySupervisorTest, RequestInTheTickAFaultStartsIsDecidedInFault)
{
  m_inputs.feedbackOk.at(core::EL) = false;

  const SupervisorOutputs_t out{step({SupervisorRequest::START_TRAJECTORY})};

  EXPECT_EQ(out.mode, Mode::FAULT);
  EXPECT_EQ(out.results.at(0).error(), RejectReason::WRONG_MODE);
}

// --- Trajectory end -----------------------------------------------------------------------

TEST_F(SafetySupervisorTest, TrajectoryEndsWhenAzAndElSettle)
{
  enter(Mode::TRAJECTORY);
  m_inputs.trajectoryEndReached = true;
  m_inputs.trajectoryLastPointUs = m_nowUs;
  m_inputs.azSettled = true;

  EXPECT_EQ(step().mode, Mode::TRAJECTORY); // el not settled yet

  m_inputs.elSettled = true;
  const SupervisorOutputs_t out{step()};
  EXPECT_EQ(out.mode, Mode::HOLD);
  EXPECT_TRUE(out.clearTrajectory);
  EXPECT_FALSE(out.clearFocus);
}

TEST_F(SafetySupervisorTest, SettledAxesDoNotEndTrajectoryBeforeItsEnd)
{
  enter(Mode::TRAJECTORY);
  m_inputs.azSettled = true;
  m_inputs.elSettled = true;

  EXPECT_EQ(step().mode, Mode::TRAJECTORY);
}

TEST_F(SafetySupervisorTest, TrajectoryEndsAtTheSettleTimeoutAfterTheLastPoint)
{
  enter(Mode::TRAJECTORY);
  m_inputs.trajectoryEndReached = true;
  m_inputs.trajectoryLastPointUs = m_nowUs;

  m_nowUs = m_inputs.trajectoryLastPointUs + SETTLE_TIMEOUT_US - 1;
  EXPECT_EQ(step().mode, Mode::TRAJECTORY);

  m_nowUs = m_inputs.trajectoryLastPointUs + SETTLE_TIMEOUT_US;
  const SupervisorOutputs_t out{step()};
  EXPECT_EQ(out.mode, Mode::HOLD);
  EXPECT_TRUE(out.clearTrajectory);
}

// --- Link and OTA -------------------------------------------------------------------------

TEST_F(SafetySupervisorTest, LinkLossStopsManualAtOnce)
{
  for (const LinkState link : {LinkState::SILENT, LinkState::DISCONNECTED})
  {
    m_supervisor = core::SafetySupervisor{CONFIG};
    m_inputs.link = LinkState::CONNECTED;
    enter(Mode::MANUAL);
    m_inputs.link = link;

    EXPECT_EQ(step().mode, Mode::HOLD);
  }
}

TEST_F(SafetySupervisorTest, LinkLossLetsTrajectoryRunToItsEnd)
{
  enter(Mode::TRAJECTORY);
  m_inputs.link = LinkState::DISCONNECTED;

  EXPECT_EQ(step().mode, Mode::TRAJECTORY);

  m_inputs.trajectoryEndReached = true;
  m_inputs.azSettled = true;
  m_inputs.elSettled = true;
  EXPECT_EQ(step().mode, Mode::HOLD);
}

TEST_F(SafetySupervisorTest, LinkLossEndsUpdating)
{
  for (const LinkState link : {LinkState::SILENT, LinkState::DISCONNECTED})
  {
    m_supervisor = core::SafetySupervisor{CONFIG};
    m_inputs.link = LinkState::CONNECTED;
    enter(Mode::UPDATING);
    m_inputs.link = link;

    EXPECT_EQ(step().mode, Mode::HOLD);
  }
}

TEST_F(SafetySupervisorTest, UpdatingLastsWhileTheUpdateIsActive)
{
  enter(Mode::UPDATING);
  EXPECT_EQ(step().mode, Mode::UPDATING);
  m_inputs.updateActive = false;

  EXPECT_EQ(step().mode, Mode::HOLD);
}

// --- Configuration ------------------------------------------------------------------------

TEST_F(SafetySupervisorTest, ApplyTakesEffectOnTheNextStepAndKeepsTheMode)
{
  enter(Mode::MANUAL);
  core::SupervisorConfig_t next{CONFIG};
  next.caps.at(core::AZ) = {.maxRateDps = 7.0, .maxAccelDps2 = 8.0};
  next.horizonLimitDeg = 50.0; // above the tube's 45°

  m_supervisor.apply(next);
  const SupervisorOutputs_t out{step()};

  EXPECT_EQ(out.mode, Mode::MANUAL);
  EXPECT_DOUBLE_EQ(out.permits.at(core::AZ).maxRateDps, 7.0);
  EXPECT_DOUBLE_EQ(out.permits.at(core::AZ).maxAccelDps2, 8.0);
  EXPECT_FALSE(out.permits.at(core::EL).allowNegative);
  EXPECT_TRUE(out.horizonLimited);
}

} // namespace
