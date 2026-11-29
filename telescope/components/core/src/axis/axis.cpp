/// @file
/// One telescope axis: measures it through PulseCapture and drives it through PwmOutput.

#include "core/axis/axis.hpp"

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
/// is applied again when the command becomes a servo pulse.
AxisSnapshot_t Axis::actuate(uint64_t nowUs, std::optional<double> setpointDeg,
                             const Permit_t& permit)
{
  m_snapshot.setpointDeg = setpointDeg;

  if (!setpointDeg || permit.outputsOff)
  {
    m_pid.reset();
    m_pwm.stop();
    m_snapshot.outputUs = std::nullopt;
    return m_snapshot;
  }

  const double command{applyPermit(m_pid.update(nowUs, *setpointDeg, m_snapshot.angleDeg), permit)};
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

double Axis::directionSign() const
{
  return m_config.reversed ? -1.0 : 1.0;
}

} // namespace core
