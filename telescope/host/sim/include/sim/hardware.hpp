/// @file
/// The core's hardware interfaces, implemented on the simulated mount.

#pragma once

#include "core/axis_id.hpp"
#include "core/hw/digital_input.hpp"
#include "core/hw/pulse_capture.hpp"
#include "core/hw/pwm_output.hpp"
#include "sim/clock.hpp"
#include "sim/mount.hpp"

#include <cstdint>
#include <optional>

namespace sim
{

/// One servo's pulse output, driving the simulated mount.
class SimPwmOutput final : public core::PwmOutput
{
public:
  /// @param[in] mount the mount; must outlive the output.
  /// @param[in] clock the telescope clock; must outlive the output.
  /// @param[in] axis the servo's axis.
  SimPwmOutput(Mount& mount, const Clock& clock, core::AxisId axis);

  /// @copydoc core::PwmOutput::setPulseUs
  void setPulseUs(uint32_t widthUs) override;

  /// @copydoc core::PwmOutput::stop
  void stop() override;

private:
  Mount& m_mount;       ///< The mount.
  const Clock& m_clock; ///< Telescope time.
  core::AxisId m_axis;  ///< The servo's axis.
};

/// One servo's feedback signal, read from the simulated mount.
class SimPulseCapture final : public core::PulseCapture
{
public:
  /// @param[in] mount the mount; must outlive the capture.
  /// @param[in] clock the telescope clock; must outlive the capture.
  /// @param[in] axis the servo's axis.
  SimPulseCapture(Mount& mount, const Clock& clock, core::AxisId axis);

  /// @copydoc core::PulseCapture::latest
  [[nodiscard]] std::optional<core::PulseSample_t> latest() override;

private:
  Mount& m_mount;       ///< The mount.
  const Clock& m_clock; ///< Telescope time.
  core::AxisId m_axis;  ///< The servo's axis.
};

/// A limit switch that is never pressed: no mechanical ends are simulated yet.
class OpenLimitSwitch final : public core::DigitalInput
{
public:
  /// @return false.
  [[nodiscard]] bool active() override;
};

} // namespace sim
