/// @file
/// PID controller from axis angle error to a speed command.

#include "core/axis/pid_controller.hpp"

#include "core/time.hpp"

#include <algorithm>
#include <cmath>

namespace core
{

PidController::PidController(const PidConfig_t& config) : m_config{config} {}

void PidController::apply(const PidConfig_t& config)
{
  m_config = config;
}

/// @details The derivative acts on the setpoint's velocity minus the measured rate, not on
/// the change in error, so a step gives no kick and a moving setpoint is not damped. The
/// integral term is clamped to `integralLimit` and does not grow while the output is
/// saturated in the direction of the error (anti-windup). It is stored as its term (gain
/// already applied), so a gain change takes effect without a jump in the output. A step with no
/// elapsed time (first update, or `now` not advancing) neither integrates nor updates the
/// derivative.
double PidController::update(uint64_t nowUs, Setpoint_t setpoint, double measuredDeg)
{
  const double errorDeg{setpoint.positionDeg - measuredDeg};
  const double proportional{m_config.kP * errorDeg};

  double integral{m_integralTerm};
  if (m_lastUs && nowUs > *m_lastUs)
  {
    const double dtSec{usToSec(nowUs - *m_lastUs)};
    const double tauSec{usToSec(m_config.derivativeFilterUs)};

    const double rawRateDps{(measuredDeg - m_lastMeasDeg) / dtSec};
    m_rateDps += (dtSec / (tauSec + dtSec)) * (rawRateDps - m_rateDps);

    integral = std::clamp(m_integralTerm + (m_config.kI * errorDeg * dtSec),
                          -m_config.integralLimit, m_config.integralLimit);
  }
  const double derivative{m_config.kD * (setpoint.velocityDps - m_rateDps)};

  // Anti-windup: keep the old integral when the new one would push further into
  // saturation in the direction of the error.
  const double unsaturated{proportional + integral + derivative};
  const bool windingUp{std::abs(unsaturated) > 1.0 && (unsaturated > 0.0) == (errorDeg > 0.0) &&
                       std::abs(integral) > std::abs(m_integralTerm)};
  if (!windingUp)
  {
    m_integralTerm = integral;
  }

  m_lastUs = nowUs;
  m_lastMeasDeg = measuredDeg;
  return std::clamp(proportional + m_integralTerm + derivative, -1.0, 1.0);
}

void PidController::reset()
{
  m_lastUs.reset();
  m_integralTerm = 0.0;
  m_rateDps = 0.0;
}

} // namespace core
