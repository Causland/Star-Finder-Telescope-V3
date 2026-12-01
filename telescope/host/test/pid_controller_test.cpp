/// @file
/// PidController turns angle error into a speed command in [-1, 1].

#include "core/axis/pid_controller.hpp"

#include <gtest/gtest.h>

#include <cstdint>

namespace
{

constexpr uint64_t TICK_US{10'000};
constexpr double EPS{1e-9};

/// Gains with only `kP` set.
constexpr core::PidConfig_t P_ONLY{.kP = 0.05, .integralLimit = 1.0};

/// Gains with only `kI` set; the integral term may reach 0.1.
constexpr core::PidConfig_t I_ONLY{.kI = 0.1, .integralLimit = 0.1};

/// Gains with only `kD` set, unfiltered.
constexpr core::PidConfig_t D_ONLY{.kD = 0.001, .integralLimit = 1.0};

/// A setpoint.
///
/// @param[in] positionDeg the setpoint angle, in degrees.
/// @param[in] velocityDps the setpoint velocity, in °/s.
///
/// @return the setpoint.
core::Setpoint_t at(double positionDeg, double velocityDps = 0.0)
{
  return {.positionDeg = positionDeg, .velocityDps = velocityDps};
}

} // namespace

TEST(PidController, ProportionalTermFollowsErrorSign)
{
  core::PidController pid{P_ONLY};

  EXPECT_NEAR(pid.update(0, at(10.0), 0.0), 0.5, EPS);
  EXPECT_NEAR(pid.update(TICK_US, at(-10.0), 0.0), -0.5, EPS);
}

TEST(PidController, OutputSaturatesAtOne)
{
  core::PidController pid{P_ONLY};

  EXPECT_DOUBLE_EQ(pid.update(0, at(100.0), 0.0), 1.0);
  EXPECT_DOUBLE_EQ(pid.update(TICK_US, at(-100.0), 0.0), -1.0);
}

TEST(PidController, IntegratesErrorOverTime)
{
  core::PidController pid{{.kI = 0.1, .integralLimit = 1.0}};

  double out{pid.update(0, at(2.0), 0.0)};
  for (uint64_t tick{1}; tick <= 50; ++tick)
  {
    out = pid.update(tick * TICK_US, at(2.0), 0.0);
  }

  // 2° for 0.5 s at 0.1 per degree-second.
  EXPECT_NEAR(out, 0.1, EPS);
}

TEST(PidController, IntegralTermIsClampedToItsLimit)
{
  core::PidController pid{I_ONLY};

  double out{pid.update(0, at(2.0), 0.0)};
  for (uint64_t tick{1}; tick <= 500; ++tick)
  {
    out = pid.update(tick * TICK_US, at(2.0), 0.0);
  }

  EXPECT_NEAR(out, I_ONLY.integralLimit, EPS);
}

TEST(PidController, DoesNotIntegrateWhileSaturated)
{
  core::PidController pid{{.kP = 1.0, .kI = 0.1, .integralLimit = 1.0}};

  (void)pid.update(0, at(100.0), 0.0);
  for (uint64_t tick{1}; tick <= 100; ++tick)
  {
    (void)pid.update(tick * TICK_US, at(100.0), 0.0);
  }

  // Back on target: a wound-up integrator would still drive the axis.
  EXPECT_NEAR(pid.update(101 * TICK_US, at(0.0), 0.0), 0.0, EPS);
}

TEST(PidController, DerivativeOpposesMeasuredMotionWhenTheSetpointIsStill)
{
  core::PidController pid{D_ONLY};
  (void)pid.update(0, at(0.0), 0.0);

  // 1° in 10 ms is 100 °/s.
  EXPECT_NEAR(pid.update(TICK_US, at(0.0), 1.0), -0.1, EPS);
}

TEST(PidController, SetpointStepGivesNoDerivativeKick)
{
  core::PidController pid{D_ONLY};
  (void)pid.update(0, at(0.0), 0.0);

  EXPECT_NEAR(pid.update(TICK_US, at(50.0), 0.0), 0.0, EPS);
}

TEST(PidController, DerivativeIsLowPassFiltered)
{
  core::PidController pid{{.kD = 0.001, .integralLimit = 1.0, .derivativeFilterUs = TICK_US}};
  (void)pid.update(0, at(0.0), 0.0);

  // A filter time constant equal to the tick passes half of a step on the first tick.
  EXPECT_NEAR(pid.update(TICK_US, at(0.0), 1.0), -0.05, EPS);
}

TEST(PidController, ResetClearsIntegralTerm)
{
  core::PidController pid{I_ONLY};
  (void)pid.update(0, at(2.0), 0.0);
  for (uint64_t tick{1}; tick <= 50; ++tick)
  {
    (void)pid.update(tick * TICK_US, at(2.0), 0.0);
  }

  pid.reset();

  EXPECT_NEAR(pid.update(51 * TICK_US, at(0.0), 0.0), 0.0, EPS);
}

TEST(PidController, FirstUpdateAfterResetHasNoDerivative)
{
  core::PidController pid{D_ONLY};
  (void)pid.update(0, at(0.0), 0.0);
  pid.reset();

  // The axis may have moved while outputs were off; that is not a measured rate.
  EXPECT_NEAR(pid.update(10 * TICK_US, at(0.0), 30.0), 0.0, EPS);
}

TEST(PidController, DerivativeIsZeroWhenMovingWithTheSetpoint)
{
  core::PidController pid{D_ONLY};
  (void)pid.update(0, at(0.0, 100.0), 0.0);

  // Measured 100 °/s, the setpoint's own velocity: no damping of the move.
  EXPECT_NEAR(pid.update(TICK_US, at(1.0, 100.0), 1.0), 0.0, EPS);
}

TEST(PidController, DerivativePushesTowardTheSetpointVelocity)
{
  core::PidController pid{D_ONLY};
  (void)pid.update(0, at(0.0, 100.0), 0.0);

  // Setpoint moving at 100 °/s, axis still.
  EXPECT_NEAR(pid.update(TICK_US, at(0.0, 100.0), 0.0), 0.1, EPS);
}
