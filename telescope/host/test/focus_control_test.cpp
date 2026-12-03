/// @file
/// FocusControl gives go-to and jog targets, and ends a move once settled.

#include "core/setpoint/focus_control.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <optional>
#include <tuple>

using core::FocusMoveKind;

namespace
{

/// The target, or NaN (failing any comparison) when there is none.
///
/// @param[in] target a focus target.
///
/// @return the angle, in degrees.
double deg(const std::optional<double>& target)
{
  return target.value_or(NAN);
}

/// A focus control under test.
class FocusControlTest : public ::testing::Test
{
protected:
  core::FocusControl m_focus; ///< The focus control under test.
};

TEST_F(FocusControlTest, NoMoveGivesNoTarget)
{
  EXPECT_FALSE(m_focus.target(false));
  EXPECT_FALSE(m_focus.snapshot());
}

TEST_F(FocusControlTest, GoToIsAbsolute)
{
  m_focus.set({.kind = FocusMoveKind::GO_TO, .deg = 120.0}, 30.0);
  EXPECT_DOUBLE_EQ(deg(m_focus.target(false)), 120.0);
}

TEST_F(FocusControlTest, JogResolvesToMeasuredPlusDelta)
{
  m_focus.set({.kind = FocusMoveKind::JOG, .deg = -15.0}, 30.0);
  EXPECT_DOUBLE_EQ(deg(m_focus.target(false)), 15.0);
  // Resolved once: later ticks do not add the delta again.
  EXPECT_DOUBLE_EQ(deg(m_focus.target(false)), 15.0);
  EXPECT_DOUBLE_EQ(deg(m_focus.snapshot()), 15.0);
}

TEST_F(FocusControlTest, SettledMoveGivesNoneAndClears)
{
  m_focus.set({.kind = FocusMoveKind::GO_TO, .deg = 120.0}, 30.0);
  std::ignore = m_focus.target(false);
  EXPECT_FALSE(m_focus.target(true));
  EXPECT_FALSE(m_focus.snapshot());
  EXPECT_FALSE(m_focus.target(false));
}

TEST_F(FocusControlTest, SettledFromThePreviousMoveIsIgnoredOnTheFirstTick)
{
  m_focus.set({.kind = FocusMoveKind::GO_TO, .deg = 120.0}, 30.0);
  EXPECT_DOUBLE_EQ(deg(m_focus.target(true)), 120.0);
  EXPECT_FALSE(m_focus.target(true));
}

TEST_F(FocusControlTest, NewMoveRestartsTheSettleCheck)
{
  m_focus.set({.kind = FocusMoveKind::GO_TO, .deg = 120.0}, 30.0);
  std::ignore = m_focus.target(false);
  m_focus.set({.kind = FocusMoveKind::GO_TO, .deg = 80.0}, 100.0);
  EXPECT_DOUBLE_EQ(deg(m_focus.target(true)), 80.0);
}

TEST_F(FocusControlTest, ClearLeavesNoTarget)
{
  m_focus.set({.kind = FocusMoveKind::GO_TO, .deg = 120.0}, 30.0);
  m_focus.clear();
  EXPECT_FALSE(m_focus.snapshot());
  EXPECT_FALSE(m_focus.target(false));
}

} // namespace
