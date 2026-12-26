/// @file
/// ManualControl gives rate and go-to targets, and ends a go-to once settled.

#include "core/az_el.hpp"
#include "core/permit.hpp"
#include "core/setpoint/manual_control.hpp"
#include "core/setpoint/shaper.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <optional>
#include <tuple>
#include <variant>

using core::AzEl_t;
using core::AzElRate_t;

namespace
{

constexpr uint64_t TICK_US{10'000};
constexpr double RATE_CAP_DPS{10.0};
constexpr double ACCEL_DPS2{20.0};
/// Slack for floating-point sums.
constexpr double EPS{1e-9};

constexpr core::Permit_t MOVE{.outputsOff = false,
                              .allowPositive = true,
                              .allowNegative = true,
                              .maxRateDps = RATE_CAP_DPS,
                              .maxAccelDps2 = ACCEL_DPS2};

/// `MOVE` with motion toward negative angles blocked.
constexpr core::Permit_t NOT_DOWN{.outputsOff = false,
                                  .allowPositive = true,
                                  .allowNegative = false,
                                  .maxRateDps = RATE_CAP_DPS,
                                  .maxAccelDps2 = ACCEL_DPS2};

/// The target's azimuth, or NaN (failing any comparison) when there is none.
///
/// @param[in] target a manual target.
///
/// @return the azimuth, in degrees.
double az(const std::optional<AzEl_t>& target)
{
  return target ? target->azDeg : NAN;
}

/// The target's elevation, or NaN when there is none.
///
/// @param[in] target a manual target.
///
/// @return the elevation, in degrees.
double el(const std::optional<AzEl_t>& target)
{
  return target ? target->elDeg : NAN;
}

/// The shaped velocity, or NaN when the shaper is idle.
///
/// @param[in] out a shaper output.
///
/// @return the velocity, in °/s.
double velocity(const core::ShaperOutput_t& out)
{
  return out.setpoint ? out.setpoint->velocityDps : NAN;
}

/// A manual control under test.
class ManualControlTest : public ::testing::Test
{
protected:
  core::ManualControl m_manual; ///< The manual control under test.
};

TEST_F(ManualControlTest, NoMoveGivesNoTarget)
{
  EXPECT_FALSE(m_manual.target(0, {}, false, MOVE));
  EXPECT_FALSE(m_manual.snapshot());
}

TEST_F(ManualControlTest, RateStartsAtThePosition)
{
  m_manual.set(AzElRate_t{.azDps = 2.0, .elDps = -1.0});
  const std::optional<AzEl_t> target{
      m_manual.target(1'000, {.azDeg = 30.0, .elDeg = 40.0}, false, MOVE)};
  EXPECT_DOUBLE_EQ(az(target), 30.0);
  EXPECT_DOUBLE_EQ(el(target), 40.0);
}

TEST_F(ManualControlTest, RateIsOneStepAheadOfThePosition)
{
  m_manual.set(AzElRate_t{.azDps = 2.0, .elDps = -1.0});
  std::ignore = m_manual.target(0, {.azDeg = 30.0, .elDeg = 40.0}, false, MOVE);
  // 0.5 s later from wherever the axis is: 31 + 2·0.5, 40 − 1·0.5.
  const std::optional<AzEl_t> target{
      m_manual.target(500'000, {.azDeg = 31.0, .elDeg = 40.0}, false, MOVE)};
  EXPECT_DOUBLE_EQ(az(target), 32.0);
  EXPECT_DOUBLE_EQ(el(target), 39.5);
}

TEST_F(ManualControlTest, RateIgnoresSettled)
{
  m_manual.set(AzElRate_t{.azDps = 0.0, .elDps = 0.0});
  std::ignore = m_manual.target(0, {.azDeg = 5.0, .elDeg = 6.0}, true, MOVE);
  EXPECT_DOUBLE_EQ(az(m_manual.target(TICK_US, {.azDeg = 5.0, .elDeg = 6.0}, true, MOVE)), 5.0);
}

TEST_F(ManualControlTest, GoToHoldsItsAnglesUntilSettled)
{
  m_manual.set(AzEl_t{.azDeg = 90.0, .elDeg = 45.0});
  EXPECT_DOUBLE_EQ(az(m_manual.target(0, {}, false, MOVE)), 90.0);
  const std::optional<AzEl_t> target{
      m_manual.target(TICK_US, {.azDeg = 10.0, .elDeg = 0.0}, false, MOVE)};
  EXPECT_DOUBLE_EQ(az(target), 90.0);
  EXPECT_DOUBLE_EQ(el(target), 45.0);
}

TEST_F(ManualControlTest, SettledGoToGivesNoneAndClears)
{
  m_manual.set(AzEl_t{.azDeg = 90.0, .elDeg = 45.0});
  std::ignore = m_manual.target(0, {}, false, MOVE);
  EXPECT_FALSE(m_manual.target(TICK_US, {}, true, MOVE));
  EXPECT_FALSE(m_manual.snapshot());
  EXPECT_FALSE(m_manual.target(2 * TICK_US, {}, false, MOVE));
}

TEST_F(ManualControlTest, SettledFromThePreviousMoveIsIgnoredOnTheFirstTick)
{
  m_manual.set(AzEl_t{.azDeg = 90.0, .elDeg = 45.0});
  // The flag describes the previous target, so the new go-to still runs.
  EXPECT_DOUBLE_EQ(az(m_manual.target(0, {}, true, MOVE)), 90.0);
}

TEST_F(ManualControlTest, GoToKeepsAnElevationBlockedForLessThanTheTimeout)
{
  m_manual.set(AzEl_t{.azDeg = 90.0, .elDeg = 5.0});
  constexpr AzEl_t POSITION{.azDeg = 0.0, .elDeg = 10.0};
  std::ignore = m_manual.target(0, POSITION, false, NOT_DOWN);
  const uint64_t justBeforeUs{core::GO_TO_BLOCKED_TIMEOUT_US - 1};
  EXPECT_DOUBLE_EQ(el(m_manual.target(justBeforeUs, POSITION, false, NOT_DOWN)), 5.0);
}

TEST_F(ManualControlTest, GoToTakesTheStoppedElevationOnceBlockedForTheTimeout)
{
  m_manual.set(AzEl_t{.azDeg = 90.0, .elDeg = 5.0});
  constexpr AzEl_t POSITION{.azDeg = 0.0, .elDeg = 10.0};
  std::ignore = m_manual.target(0, POSITION, false, NOT_DOWN);
  const std::optional<AzEl_t> target{
      m_manual.target(core::GO_TO_BLOCKED_TIMEOUT_US, POSITION, false, NOT_DOWN)};
  EXPECT_DOUBLE_EQ(az(target), 90.0);
  EXPECT_DOUBLE_EQ(el(target), 10.0);
}

TEST_F(ManualControlTest, AClearedBlockRestartsTheGoToTimeout)
{
  m_manual.set(AzEl_t{.azDeg = 90.0, .elDeg = 5.0});
  constexpr AzEl_t POSITION{.azDeg = 0.0, .elDeg = 10.0};
  std::ignore = m_manual.target(0, POSITION, false, NOT_DOWN);
  std::ignore = m_manual.target(TICK_US, POSITION, false, MOVE);
  EXPECT_DOUBLE_EQ(el(m_manual.target(core::GO_TO_BLOCKED_TIMEOUT_US, POSITION, false, NOT_DOWN)),
                   5.0);
}

TEST_F(ManualControlTest, NewMoveReplacesTheCurrentOne)
{
  m_manual.set(AzEl_t{.azDeg = 90.0, .elDeg = 45.0});
  std::ignore = m_manual.target(0, {}, false, MOVE);
  m_manual.set(AzElRate_t{.azDps = 1.0, .elDps = 0.0});
  const std::optional<core::ManualTarget>& move{m_manual.snapshot()};
  EXPECT_TRUE(move && std::holds_alternative<AzElRate_t>(*move));
  // A new set restarts the time step.
  EXPECT_DOUBLE_EQ(az(m_manual.target(5 * TICK_US, {.azDeg = 7.0, .elDeg = 0.0}, false, MOVE)),
                   7.0);
}

TEST_F(ManualControlTest, ClearDropsTheMove)
{
  m_manual.set(AzElRate_t{.azDps = 1.0, .elDps = 0.0});
  m_manual.clear();
  EXPECT_FALSE(m_manual.target(0, {}, false, MOVE));
  EXPECT_FALSE(m_manual.snapshot());
}

/// Manual control feeding a real shaper on azimuth, the way the control loop wires them.
class ManualWithShaperTest : public ManualControlTest
{
protected:
  /// Run one tick: manual target from the previous tick's shaped position and settled
  /// flag, then shape it.
  ///
  /// @param[in] permit the az permit.
  ///
  /// @return the shaper's output.
  core::ShaperOutput_t tick(const core::Permit_t& permit = MOVE)
  {
    const AzEl_t position{.azDeg = m_positionDeg, .elDeg = 0.0};
    const std::optional<AzEl_t> target{m_manual.target(m_nowUs, position, m_settled, MOVE)};
    const std::optional<double> azTarget{target ? std::optional<double>{target->azDeg}
                                                : std::nullopt};
    const core::ShaperOutput_t out{m_shaper.shape(m_nowUs, azTarget, permit, m_positionDeg)};
    if (out.setpoint)
    {
      m_positionDeg = out.setpoint->positionDeg;
    }
    m_settled = out.settled;
    m_nowUs += TICK_US;
    return out;
  }

  core::Shaper m_shaper{core::ShaperConfig_t{.settleToleranceDeg = 0.1}}; ///< Az shaper.
  uint64_t m_nowUs{};                                                     ///< Current time, in µs.
  double m_positionDeg{}; ///< Shaped (and, here, measured) az position, in degrees.
  bool m_settled{};       ///< The previous tick's settled flag.
};

TEST_F(ManualWithShaperTest, RateReachesItsSpeedWithinTheAccelerationCap)
{
  constexpr double RATE_DPS{4.0};
  m_manual.set(AzElRate_t{.azDps = RATE_DPS, .elDps = 0.0});
  double previousDps{};
  core::ShaperOutput_t out{};
  // 4 °/s at 20 °/s² takes 0.2 s; run 1 s.
  for (int i{}; i < 100; ++i)
  {
    out = tick();
    const double velocityDps{velocity(out)};
    EXPECT_LE(std::abs(velocityDps - previousDps), (ACCEL_DPS2 * 0.01) + EPS) << "tick " << i;
    EXPECT_LE(velocityDps, RATE_DPS + EPS) << "tick " << i;
    previousDps = velocityDps;
  }
  EXPECT_NEAR(previousDps, RATE_DPS, EPS);
}

TEST_F(ManualWithShaperTest, BlockedDirectionDoesNotLetTheTargetRunAway)
{
  m_manual.set(AzElRate_t{.azDps = 5.0, .elDps = 0.0});
  core::Permit_t blocked{MOVE};
  blocked.allowPositive = false;
  for (int i{}; i < 100; ++i)
  {
    std::ignore = tick(blocked);
  }
  EXPECT_DOUBLE_EQ(m_positionDeg, 0.0);
  // Unblocked, the axis starts from rest: no catch-up burst toward a far target.
  const core::ShaperOutput_t out{tick()};
  EXPECT_LE(velocity(out), (ACCEL_DPS2 * 0.01) + EPS);
}

TEST_F(ManualWithShaperTest, GoToEndsWithNoTargetOnceSettled)
{
  m_manual.set(AzEl_t{.azDeg = 2.0, .elDeg = 0.0});
  core::ShaperOutput_t out{};
  int ticks{};
  while (m_manual.snapshot() && ticks < 1'000)
  {
    out = tick();
    ++ticks;
  }
  EXPECT_FALSE(m_manual.snapshot());
  EXPECT_DOUBLE_EQ(m_positionDeg, 2.0);
  // The tick after settling has no target, so the shaper goes idle.
  EXPECT_FALSE(out.setpoint);
}

} // namespace
