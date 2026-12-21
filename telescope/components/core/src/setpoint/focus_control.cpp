/// @file
/// Focus go-to and jog targets.

#include "core/setpoint/focus_control.hpp"

#include <optional>

namespace core
{

void FocusControl::set(const FocusMove_t& move, double measuredDeg)
{
  m_targetDeg = move.kind == FocusMoveKind::JOG ? measuredDeg + move.deg : move.deg;
  m_started = false;
}

void FocusControl::clear()
{
  m_targetDeg.reset();
  m_started = false;
}

/// @details
/// The settled flag comes from the previous tick, so on the first call after `set` it
/// describes the previous target and is ignored. The permit is this tick's, so a blocked
/// direction ends the move on any call, the first included: a move into a limit switch
/// never settles, and would otherwise keep the servo powered.
std::optional<double> FocusControl::target(bool settled, const Permit_t& permit, double measuredDeg)
{
  if (m_targetDeg && ((m_started && settled) || blocks(permit, *m_targetDeg - measuredDeg)))
  {
    clear();
  }
  m_started = m_targetDeg.has_value();
  return m_targetDeg;
}

std::optional<double> FocusControl::snapshot() const
{
  return m_targetDeg;
}

} // namespace core
