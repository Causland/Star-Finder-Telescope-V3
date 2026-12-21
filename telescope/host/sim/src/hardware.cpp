/// @file
/// The core's hardware interfaces, implemented on the simulated mount.

#include "sim/hardware.hpp"

#include <cmath>
#include <numbers>

namespace sim
{

SimPwmOutput::SimPwmOutput(Mount& mount, core::AxisId axis) : m_mount{mount}, m_axis{axis} {}

void SimPwmOutput::setPulseUs(uint32_t widthUs)
{
  m_mount.setPulseUs(m_axis, widthUs);
}

void SimPwmOutput::stop()
{
  m_mount.stopPulses(m_axis);
}

SimPulseCapture::SimPulseCapture(Mount& mount, core::AxisId axis) : m_mount{mount}, m_axis{axis} {}

std::optional<core::PulseSample_t> SimPulseCapture::latest()
{
  return m_mount.feedback(m_axis);
}

bool OpenLimitSwitch::active()
{
  return false;
}

SimImu::SimImu(Mount& mount) : m_mount{mount} {}

std::optional<core::ImuSample_t> SimImu::read()
{
  const MountTruth_t truth{m_mount.truth()};
  const double elevationRad{truth.axes.at(core::EL).axisDeg * std::numbers::pi / 180.0};
  return core::ImuSample_t{
      .accelG = {.x = std::sin(elevationRad), .y = 0.0, .z = std::cos(elevationRad)},
      .magUT = std::nullopt,
      .atUs = truth.atUs};
}

std::size_t SilentByteStream::read(std::span<std::byte> /*out*/)
{
  return 0;
}

} // namespace sim
