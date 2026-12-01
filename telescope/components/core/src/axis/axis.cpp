/// @file
/// One telescope axis: measures it through PulseCapture and drives it through PwmOutput.

#include "core/axis/axis.hpp"

#include <algorithm>
#include <cmath>

namespace core
{

Axis::Axis(const AxisConfig_t& config, PulseCapture& capture, PwmOutput& pwm)
    : m_config{config}, m_capture{capture}, m_pwm{pwm}, m_unwrapper{config.feedback},
      m_pid{config.pid}
{
}

void Axis::apply(const AxisConfig_t& config)
{
  AxisConfig_t next{config};
  next.gearRatio = m_config.gearRatio;
  next.reversed = m_config.reversed;
  next.feedback.dutyMin = m_config.feedback.dutyMin;
  next.feedback.dutyMax = m_config.feedback.dutyMax;

  m_config = next;
  m_unwrapper.apply(next.feedback);
  m_pid.apply(next.pid);
}

AxisSnapshot_t Axis::measure(uint64_t nowUs)
{
  const ShaftAngle_t shaft{m_unwrapper.update(nowUs, m_capture.latest())};

  m_snapshot.angleDeg = directionSign() * shaft.angleDeg / m_config.gearRatio;
  m_snapshot.epoch = shaft.epoch;
  m_snapshot.feedbackOk = shaft.feedbackOk;
  return m_snapshot;
}

/// @details The controller works in axis degrees and axis directions; the direction sign
/// is applied again when the command becomes a servo pulse. The setpoint velocity is fed
/// forward at the shaft (× gear ratio), where the servo's speed curve applies; below the
/// servo's minimum speed the feedforward is 0 and the hold band takes over.
AxisSnapshot_t Axis::actuate(uint64_t nowUs, std::optional<Setpoint_t> setpoint,
                             const Permit_t& permit)
{
  m_snapshot.setpointDeg = setpoint ? std::optional<double>{setpoint->positionDeg} : std::nullopt;

  if (!setpoint || permit.outputsOff)
  {
    m_pid.reset();
    m_holding = false;
    m_lastErrorDeg = std::nullopt;
    m_pwm.stop();
    m_snapshot.outputUs = std::nullopt;
    return m_snapshot;
  }

  const double feedforward{
      speedCommand(setpoint->velocityDps * m_config.gearRatio, m_config.output)};
  double command{};
  if (updateHold(setpoint->positionDeg - m_snapshot.angleDeg, feedforward == 0.0))
  {
    m_pid.reset();
  }
  else
  {
    const double correction{m_pid.update(nowUs, *setpoint, m_snapshot.angleDeg)};
    command = applyPermit(std::clamp(feedforward + correction, -1.0, 1.0), permit);
  }
  const uint32_t widthUs{pulseWidthUs(directionSign() * command, m_config.output)};

  m_pwm.setPulseUs(widthUs);
  m_snapshot.outputUs = widthUs;
  return m_snapshot;
}

double Axis::applyPermit(double command, const Permit_t& permit)
{
  const bool blocked{(command > 0.0 && !permit.allowPositive) ||
                     (command < 0.0 && !permit.allowNegative)};
  if (!blocked)
  {
    return command;
  }
  m_pid.reset();
  return 0.0;
}

/// @details Hold starts only when the target is reached (error zero, or its sign flipped
/// since the last tick) within the band, so a new move inside the band is still carried
/// out, and each tracking burst catches up with the setpoint instead of stopping at the
/// edge of the band. A setpoint moving faster than the servo's slowest speed never holds:
/// with feedforward the error sits near zero while moving, and holding would stutter.
bool Axis::updateHold(double errorDeg, bool slow)
{
  const double bandDeg{m_config.holdBandDeg};
  const bool reached{errorDeg == 0.0 ||
                     (m_lastErrorDeg && std::signbit(*m_lastErrorDeg) != std::signbit(errorDeg))};
  m_lastErrorDeg = errorDeg;

  if (!slow || bandDeg <= 0.0 || std::abs(errorDeg) > bandDeg)
  {
    m_holding = false;
  }
  else if (reached)
  {
    m_holding = true;
  }
  return m_holding;
}

double Axis::directionSign() const
{
  return m_config.reversed ? -1.0 : 1.0;
}

} // namespace core
