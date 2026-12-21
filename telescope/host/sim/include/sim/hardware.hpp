/// @file
/// The core's hardware interfaces, implemented on the simulated mount.

#pragma once

#include "core/axis_id.hpp"
#include "core/hw/digital_input.hpp"
#include "core/hw/pulse_capture.hpp"
#include "core/hw/pwm_output.hpp"
#include "sim/clock.hpp"
#include "sim/mount.hpp"
#include "sim/time_source.hpp"

#include <cstdint>
#include <optional>

namespace sim
{

/// One servo's pulse output, driving the simulated mount.
class SimPwmOutput final : public core::PwmOutput
{
public:
  /// @param[in] mount the mount; must outlive the output.
  /// @param[in] time the telescope time; must outlive the output.
  /// @param[in] axis the servo's axis.
  SimPwmOutput(Mount& mount, const TimeSource& time, core::AxisId axis);

  /// @copydoc core::PwmOutput::setPulseUs
  void setPulseUs(uint32_t widthUs) override;

  /// @copydoc core::PwmOutput::stop
  void stop() override;

private:
  Mount& m_mount;           ///< The mount.
  const TimeSource& m_time; ///< Telescope time.
  core::AxisId m_axis;      ///< The servo's axis.
};

/// One servo's feedback signal, read from the simulated mount.
class SimPulseCapture final : public core::PulseCapture
{
public:
  /// @param[in] mount the mount; must outlive the capture.
  /// @param[in] time the telescope time; must outlive the capture.
  /// @param[in] axis the servo's axis.
  SimPulseCapture(Mount& mount, const TimeSource& time, core::AxisId axis);

  /// @copydoc core::PulseCapture::latest
  [[nodiscard]] std::optional<core::PulseSample_t> latest() override;

private:
  Mount& m_mount;           ///< The mount.
  const TimeSource& m_time; ///< Telescope time.
  core::AxisId m_axis;      ///< The servo's axis.
};

/// One limit switch at an end of an axis's travel, read from the simulated mount.
class SimLimitSwitch final : public core::DigitalInput
{
public:
  /// @param[in] mount the mount; must outlive the switch.
  /// @param[in] time the telescope time; must outlive the switch.
  /// @param[in] axis the switch's axis.
  /// @param[in] end the end of travel the switch is at.
  SimLimitSwitch(Mount& mount, const TimeSource& time, core::AxisId axis, LimitEnd end);

  /// @return true while the switch is pressed (see `Mount::limitSwitch`).
  [[nodiscard]] bool active() override;

private:
  Mount& m_mount;           ///< The mount.
  const TimeSource& m_time; ///< Telescope time.
  core::AxisId m_axis;      ///< The switch's axis.
  LimitEnd m_end;           ///< The switch's end.
};

} // namespace sim
