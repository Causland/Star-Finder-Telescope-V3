/// @file
/// The core's hardware interfaces, implemented on the simulated mount.

#pragma once

#include "core/axis_id.hpp"
#include "core/hw/byte_stream.hpp"
#include "core/hw/digital_input.hpp"
#include "core/hw/imu_sensor.hpp"
#include "core/hw/pulse_capture.hpp"
#include "core/hw/pwm_output.hpp"
#include "sim/clock.hpp"
#include "sim/mount.hpp"
#include "sim/time_source.hpp"

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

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

/// The tube's accelerometer, from the mount's true elevation, with no magnetometer.
///
/// A reading is taken at each call. With the tube at elevation e, gravity's reaction (1 g up)
/// in the tube frame is (sin e, 0, cos e): x along the tube, y along the elevation axis.
class SimImu final : public core::ImuSensor
{
public:
  /// @param[in] mount the mount; must outlive the IMU.
  /// @param[in] clock the telescope clock; must outlive the IMU.
  SimImu(Mount& mount, const Clock& clock);

  /// @copydoc core::ImuSensor::read
  [[nodiscard]] std::optional<core::ImuSample_t> read() override;

private:
  Mount& m_mount;       ///< The mount.
  const Clock& m_clock; ///< Telescope time.
};

/// A serial line with nothing on it: no GPS receiver is simulated yet.
class SilentByteStream final : public core::ByteStream
{
public:
  /// @return 0.
  [[nodiscard]] std::size_t read(std::span<std::byte> out) override;
};

} // namespace sim
