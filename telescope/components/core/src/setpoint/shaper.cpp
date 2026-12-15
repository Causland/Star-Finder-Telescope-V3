/// @file
/// Trapezoidal setpoint shaper for one axis.

#include "core/setpoint/shaper.hpp"

#include "core/time.hpp"

#include <algorithm>
#include <cmath>

namespace core
{
namespace
{
/// Rounding allowance on the acceleration limit when landing on the target, in °/s. The
/// velocity drifts by ~1e-12 °/s over a long move; without this the exact landing can
/// look like it breaks the limit, and the step goes past the target instead.
constexpr double LANDING_SLACK_DPS{1e-9};

/// The sign of a value.
///
/// @param[in] value the value.
///
/// @return +1, -1, or 0.
double sign(double value)
{
  if (value > 0.0)
  {
    return 1.0;
  }
  if (value < 0.0)
  {
    return -1.0;
  }
  return 0.0;
}
} // namespace

Shaper::Shaper(const ShaperConfig_t& config) : m_config{config} {}

void Shaper::apply(const ShaperConfig_t& config)
{
  m_config = config;
}

ShaperOutput_t Shaper::shape(uint64_t nowUs, std::optional<double> targetDeg,
                             const Permit_t& permit, double measuredDeg)
{
  if (!targetDeg || permit.outputsOff)
  {
    m_active = false;
    m_velocityDps = {};
    return {};
  }

  if (!m_active)
  {
    m_active = true;
    m_positionDeg = measuredDeg;
    m_velocityDps = {};
    m_accelDps2 = permit.maxAccelDps2;
  }
  else if (nowUs > m_lastUs)
  {
    advance(nowUs, *targetDeg, permit);
  }
  m_lastUs = nowUs;
  m_lastTargetDeg = *targetDeg;

  const bool settled{m_positionDeg == *targetDeg && m_velocityDps == 0.0 &&
                     std::abs(measuredDeg - *targetDeg) <= m_config.settleToleranceDeg};
  return {.setpoint = Setpoint_t{.positionDeg = m_positionDeg, .velocityDps = m_velocityDps},
          .settled = settled};
}

/// @details
/// The target's velocity is its change since the previous tick. A new target (a step)
/// therefore looks fast for one tick; the acceleration limit keeps that to one tick's
/// worth of extra speed, which the braking speed absorbs on the next.
///
/// The wanted velocity is the target's velocity plus the braking speed: the fastest
/// speed, relative to the target, from which decelerating by `maxAccel` every tick stops
/// exactly on it. The braking distance is where the target would be left if the shaper
/// moved at the target's speed this tick; the error to this tick's target already
/// includes the target's motion, and counting it twice settles one tick ahead. For the discrete
/// steps used here (position += velocity·dt, then velocity −= accel·dt) that speed v satisfies
/// v²/(2a) + v·dt/2 = distance. The wanted velocity is capped at `maxRate`, then its change from
/// the previous velocity is limited to accel·dt.
///
/// When the step would reach or pass the target and the speed that lands exactly on it
/// is within the acceleration limit, the position lands on the target and the velocity
/// becomes that speed. For a fixed target that speed is at most accel·dt, so the next
/// tick stops; for a moving target it is the target's own speed, so tracking has no lag.
///
/// A blocked direction zeroes the velocity before the step, so the position holds.
///
/// Caps can change mid-move (a config change). A lower acceleration cap waits until the
/// shaper is at rest: braking with it from the present speed could not stop in the
/// distance left, and would run past the target. A lower rate cap is reached by
/// decelerating, not in one step.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): private; time, angle, and permit.
void Shaper::advance(uint64_t nowUs, double targetDeg, const Permit_t& permit)
{
  const double dtSec{usToSec(nowUs - m_lastUs)};
  m_accelDps2 =
      m_velocityDps == 0.0 ? permit.maxAccelDps2 : std::max(m_accelDps2, permit.maxAccelDps2);
  const double accelStep{m_accelDps2 * dtSec};
  const double rateCap{std::max(permit.maxRateDps, std::abs(m_velocityDps) - accelStep)};

  const double targetDps{(targetDeg - m_lastTargetDeg) / dtSec};

  const double errorDeg{targetDeg - m_positionDeg};
  const double relativeDeg{errorDeg - (targetDps * dtSec)};
  const double brakingDps{
      std::sqrt((accelStep * accelStep / 4.0) + (2.0 * m_accelDps2 * std::abs(relativeDeg))) -
      (accelStep / 2.0)};
  const double wantedDps{
      std::clamp(targetDps + (sign(relativeDeg) * brakingDps), -rateCap, rateCap)};
  double velocityDps{std::clamp(wantedDps, m_velocityDps - accelStep, m_velocityDps + accelStep)};
  velocityDps = std::clamp(velocityDps, -rateCap, rateCap);

  if (blocks(permit, velocityDps))
  {
    velocityDps = 0.0;
  }

  // Compare positions, not distances, so rounding cannot step just past the target.
  const double nextDeg{m_positionDeg + (velocityDps * dtSec)};
  const double arriveDps{errorDeg / dtSec};
  const bool reaches{errorDeg != 0.0 && sign(targetDeg - nextDeg) != sign(errorDeg)};
  if (reaches && std::abs(arriveDps - m_velocityDps) <= accelStep + LANDING_SLACK_DPS)
  {
    m_positionDeg = targetDeg;
    m_velocityDps = arriveDps;
    return;
  }

  m_positionDeg = nextDeg;
  m_velocityDps = velocityDps;
}

} // namespace core
