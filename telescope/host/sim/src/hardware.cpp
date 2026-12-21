/// @file
/// The core's hardware interfaces, implemented on the simulated mount.

#include "sim/hardware.hpp"

namespace sim
{

SimPwmOutput::SimPwmOutput(Mount& mount, const Clock& clock, core::AxisId axis)
    : m_mount{mount}, m_clock{clock}, m_axis{axis}
{
}

void SimPwmOutput::setPulseUs(uint32_t widthUs)
{
  m_mount.setPulseUs(m_clock.nowUs(), m_axis, widthUs);
}

void SimPwmOutput::stop()
{
  m_mount.stopPulses(m_clock.nowUs(), m_axis);
}

SimPulseCapture::SimPulseCapture(Mount& mount, const Clock& clock, core::AxisId axis)
    : m_mount{mount}, m_clock{clock}, m_axis{axis}
{
}

std::optional<core::PulseSample_t> SimPulseCapture::latest()
{
  return m_mount.feedback(m_clock.nowUs(), m_axis);
}

bool OpenLimitSwitch::active()
{
  return false;
}

} // namespace sim
