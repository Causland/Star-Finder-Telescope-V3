/// @file
/// The core's hardware interfaces, implemented on the simulated mount.

#include "sim/hardware.hpp"

namespace sim
{

SimPwmOutput::SimPwmOutput(Mount& mount, const TimeSource& time, core::AxisId axis)
    : m_mount{mount}, m_time{time}, m_axis{axis}
{
}

void SimPwmOutput::setPulseUs(uint32_t widthUs)
{
  m_mount.setPulseUs(m_time.nowUs(), m_axis, widthUs);
}

void SimPwmOutput::stop()
{
  m_mount.stopPulses(m_time.nowUs(), m_axis);
}

SimPulseCapture::SimPulseCapture(Mount& mount, const TimeSource& time, core::AxisId axis)
    : m_mount{mount}, m_time{time}, m_axis{axis}
{
}

std::optional<core::PulseSample_t> SimPulseCapture::latest()
{
  return m_mount.feedback(m_time.nowUs(), m_axis);
}

SimLimitSwitch::SimLimitSwitch(Mount& mount, const TimeSource& time, core::AxisId axis,
                               LimitEnd end)
    : m_mount{mount}, m_time{time}, m_axis{axis}, m_end{end}
{
}

bool SimLimitSwitch::active()
{
  return m_mount.limitSwitch(m_time.nowUs(), m_axis, m_end);
}

} // namespace sim
