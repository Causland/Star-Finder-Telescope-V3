/// @file
/// Shaper turns a target into a setpoint within the permit's caps and directions.

#include "core/permit.hpp"
#include "core/setpoint/shaper.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <optional>

namespace
{

constexpr uint64_t TICK_US{10'000};
constexpr double TICK_SEC{0.01};
constexpr double RATE_DPS{10.0};
constexpr double ACCEL_DPS2{20.0};
constexpr double TOLERANCE_DEG{0.5};
/// Slack for floating-point sums in cap checks.
constexpr double EPS{1e-9};

constexpr core::ShaperConfig_t CONFIG{.settleToleranceDeg = TOLERANCE_DEG};

constexpr core::Permit_t MOVE{.outputsOff = false,
                              .allowPositive = true,
                              .allowNegative = true,
                              .maxRateDps = RATE_DPS,
                              .maxAccelDps2 = ACCEL_DPS2};

/// The shaped position, or NaN (failing any comparison) when idle.
///
/// @param[in] out a shaper output.
///
/// @return the position, in degrees.
double position(const core::ShaperOutput_t& out)
{
  return out.setpoint ? out.setpoint->positionDeg : NAN;
}

/// The shaped velocity, or 0 when idle.
///
/// @param[in] out a shaper output.
///
/// @return the velocity, in °/s.
double velocity(const core::ShaperOutput_t& out)
{
  return out.setpoint ? out.setpoint->velocityDps : 0.0;
}

/// A shaper and a clock; the measured angle follows the setpoint unless a test sets it.
class ShaperTest : public ::testing::Test
{
protected:
  /// Shape one tick at the current time, then advance the clock.
  ///
  /// @param[in] targetDeg the target, or none.
  /// @param[in] permit the permit for this tick.
  ///
  /// @return the shaper's output.
  core::ShaperOutput_t tick(std::optional<double> targetDeg, const core::Permit_t& permit = MOVE)
  {
    const core::ShaperOutput_t out{
        m_shaper.shape(m_nowUs, targetDeg, permit, m_measuredDeg.value_or(m_followDeg))};
    if (out.setpoint)
    {
      m_followDeg = position(out);
    }
    m_nowUs += TICK_US;
    return out;
  }

  /// Run ticks toward a fixed target, checking the caps on every tick.
  ///
  /// @param[in] targetDeg the target.
  /// @param[in] ticks how many ticks to run.
  ///
  /// @return the last tick's output.
  // NOLINTNEXTLINE(bugprone-easily-swappable-parameters): test helper; units are in the names.
  core::ShaperOutput_t runChecked(double targetDeg, int ticks)
  {
    core::ShaperOutput_t out{tick(targetDeg)};
    for (int i{1}; i < ticks; ++i)
    {
      const double previousDps{velocity(out)};
      out = tick(targetDeg);
      EXPECT_LE(std::abs(velocity(out)), RATE_DPS + EPS) << "tick " << i;
      EXPECT_LE(std::abs(velocity(out) - previousDps), (ACCEL_DPS2 * TICK_SEC) + EPS)
          << "tick " << i;
    }
    return out;
  }

  core::Shaper m_shaper{CONFIG};       ///< The shaper under test.
  uint64_t m_nowUs{1'000'000};         ///< Current telescope time, in µs.
  std::optional<double> m_measuredDeg; ///< Measured angle; none follows the setpoint.
  double m_followDeg{};                ///< Last setpoint, used as the measured angle.
};

} // namespace

TEST_F(ShaperTest, NoTargetIsIdle)
{
  const core::ShaperOutput_t out{tick(std::nullopt)};

  EXPECT_FALSE(out.setpoint);
  EXPECT_EQ(velocity(out), 0.0);
  EXPECT_FALSE(out.settled);
}

TEST_F(ShaperTest, StartsAtTheMeasuredAngleWithZeroVelocity)
{
  m_measuredDeg = 30.0;

  const core::ShaperOutput_t out{tick(100.0)};

  ASSERT_TRUE(out.setpoint);
  EXPECT_EQ(position(out), 30.0);
  EXPECT_EQ(velocity(out), 0.0);
}

TEST_F(ShaperTest, GoToStaysWithinCapsAndStopsExactlyOnTheTarget)
{
  // 100° at 10°/s with 20°/s² ramps: 0.5 s up, 9.5 s at 10°/s, 0.5 s down = 10.5 s.
  core::ShaperOutput_t out{tick(0.0)};
  double peakDps{};
  int ticks{};
  while ((ticks == 0 || !out.settled) && ticks < 2000)
  {
    const double previousDps{velocity(out)};
    out = tick(100.0);
    ++ticks;
    ASSERT_TRUE(out.setpoint);
    EXPECT_LE(position(out), 100.0) << "overshoot at tick " << ticks;
    EXPECT_LE(std::abs(velocity(out)), RATE_DPS + EPS);
    EXPECT_LE(std::abs(velocity(out) - previousDps), (ACCEL_DPS2 * TICK_SEC) + EPS);
    peakDps = std::max(peakDps, velocity(out));
  }

  EXPECT_TRUE(out.settled);
  EXPECT_EQ(position(out), 100.0);
  EXPECT_EQ(velocity(out), 0.0);
  EXPECT_DOUBLE_EQ(peakDps, RATE_DPS);
  EXPECT_NEAR(ticks * TICK_SEC, 10.5, 0.05);
}

TEST_F(ShaperTest, GoToNegativeStopsExactlyOnTheTarget)
{
  const core::ShaperOutput_t out{runChecked(-7.3, 300)};

  EXPECT_TRUE(out.settled);
  EXPECT_EQ(position(out), -7.3);
}

TEST_F(ShaperTest, ShortGoToNeverReachesTheRateCap)
{
  // 1° with 20°/s² ramps: triangular profile, peak √(a·d) ≈ 4.5°/s.
  (void)tick(0.0);
  double peakDps{};
  for (int i{}; i < 100; ++i)
  {
    peakDps = std::max(peakDps, velocity(tick(1.0)));
  }

  EXPECT_LT(peakDps, 5.0);
  EXPECT_GT(peakDps, 4.0);
}

TEST_F(ShaperTest, SettledNeedsTheMeasuredAngleWithinTolerance)
{
  (void)runChecked(10.0, 300);

  m_measuredDeg = 10.0 + TOLERANCE_DEG + 0.01;
  EXPECT_FALSE(tick(10.0).settled);

  m_measuredDeg = 10.0 - TOLERANCE_DEG;
  EXPECT_TRUE(tick(10.0).settled);
}

TEST_F(ShaperTest, TracksAMovingTargetWithNoLag)
{
  // Target starts at 5° and moves at 1°/s; after 3 s the setpoint sits on it.
  m_measuredDeg = 5.0;
  double targetDeg{5.0};
  core::ShaperOutput_t out{tick(targetDeg)};
  for (int i{}; i < 300; ++i)
  {
    targetDeg += 1.0 * TICK_SEC;
    out = tick(targetDeg);
  }

  EXPECT_NEAR(position(out), targetDeg, 1e-9);
  EXPECT_NEAR(velocity(out), 1.0, 1e-6);
  EXPECT_FALSE(out.settled);
}

TEST_F(ShaperTest, BlockedDirectionStopsAtOnce)
{
  (void)tick(0.0);
  core::ShaperOutput_t out{};
  for (int i{}; i < 100; ++i)
  {
    out = tick(100.0);
  }
  ASSERT_DOUBLE_EQ(velocity(out), RATE_DPS);
  const double heldDeg{position(out)};

  core::Permit_t blocked{MOVE};
  blocked.allowPositive = false;
  out = tick(100.0, blocked);
  EXPECT_EQ(velocity(out), 0.0);
  EXPECT_EQ(position(out), heldDeg);
  EXPECT_EQ(position(tick(100.0, blocked)), heldDeg);
}

TEST_F(ShaperTest, UnblockedDirectionStillMoves)
{
  core::Permit_t blocked{MOVE};
  blocked.allowPositive = false;
  (void)tick(0.0, blocked);

  const core::ShaperOutput_t out{tick(-5.0, blocked)};

  EXPECT_LT(velocity(out), 0.0);
  EXPECT_LT(position(out), 0.0);
}

TEST_F(ShaperTest, ReleasedBlockRejoinsAMovingTargetWithinCaps)
{
  // Elevation target descends at 2°/s; the horizon blocks downward motion for 1 s.
  core::Permit_t horizon{MOVE};
  horizon.allowNegative = false;
  m_measuredDeg = 20.0;
  double targetDeg{20.0};
  core::ShaperOutput_t out{tick(targetDeg)};
  for (int i{}; i < 100; ++i)
  {
    targetDeg -= 2.0 * TICK_SEC;
    out = tick(targetDeg, horizon);
  }
  ASSERT_EQ(position(out), 20.0);

  for (int i{}; i < 300; ++i)
  {
    const double previousDps{velocity(out)};
    targetDeg -= 2.0 * TICK_SEC;
    out = tick(targetDeg);
    EXPECT_LE(std::abs(velocity(out)), RATE_DPS + EPS) << "tick " << i;
    EXPECT_LE(std::abs(velocity(out) - previousDps), (ACCEL_DPS2 * TICK_SEC) + EPS) << "tick " << i;
  }
  EXPECT_NEAR(position(out), targetDeg, 1e-9);
  EXPECT_NEAR(velocity(out), -2.0, 1e-6);
}

TEST_F(ShaperTest, OutputsOffGoesIdleAndRestartsFromTheMeasuredAngle)
{
  (void)runChecked(50.0, 50);

  EXPECT_FALSE(tick(50.0, core::Permit_t{}).setpoint);

  m_measuredDeg = 42.0; // drifted while unpowered
  const core::ShaperOutput_t out{tick(50.0)};
  EXPECT_EQ(position(out), 42.0);
  EXPECT_EQ(velocity(out), 0.0);
}

TEST_F(ShaperTest, NoTargetGoesIdleAndRestartsFromTheMeasuredAngle)
{
  (void)runChecked(50.0, 50);

  EXPECT_FALSE(tick(std::nullopt).setpoint);

  m_measuredDeg = -3.0;
  EXPECT_EQ(position(tick(50.0)), -3.0);
}

TEST_F(ShaperTest, LoweredRateCapIsReachedByDecelerating)
{
  double previousDps{velocity(runChecked(100.0, 100))};
  ASSERT_GT(previousDps, 4.0);

  core::Permit_t slow{MOVE};
  slow.maxRateDps = 4.0;
  while (previousDps > 4.0)
  {
    const double dps{velocity(tick(100.0, slow))};
    ASSERT_LT(dps, previousDps);
    ASSERT_LE(previousDps - dps, (ACCEL_DPS2 * TICK_SEC) + EPS);
    previousDps = dps;
  }
  EXPECT_DOUBLE_EQ(previousDps, 4.0);
}

TEST_F(ShaperTest, TimeStepIsFromThePreviousCall)
{
  (void)tick(100.0);
  m_nowUs += TICK_US; // 20 ms since the previous call

  // 20°/s² for 20 ms.
  EXPECT_DOUBLE_EQ(velocity(tick(100.0)), 0.4);
}

TEST_F(ShaperTest, ApplyChangesTheSettleTolerance)
{
  (void)runChecked(10.0, 300);
  m_measuredDeg = 10.8;
  ASSERT_FALSE(tick(10.0).settled);

  m_shaper.apply({.settleToleranceDeg = 1.0});

  EXPECT_TRUE(tick(10.0).settled);
}
