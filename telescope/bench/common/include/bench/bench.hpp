/// @file
/// The bench servos' wiring, measured configuration, and drivers, shared by the bench apps.

#pragma once

#include "core/axis/axis.hpp"
#include "core/config/config.hpp"
#include "core/config/default_config.hpp"
#include "core/setpoint/shaper.hpp"
#include "esp32/mcpwm_pulse_capture.hpp"
#include "esp32/mcpwm_pwm_output.hpp"

#include <freertos/FreeRTOS.h>

#include <cstdint>

namespace bench
{

/// GPIO wired to the azimuth servo's control line (white).
inline constexpr int AZ_CONTROL_GPIO{18};

/// GPIO wired to the azimuth servo's feedback line (yellow).
inline constexpr int AZ_FEEDBACK_GPIO{19};

/// GPIO wired to the elevation servo's control line (white).
inline constexpr int EL_CONTROL_GPIO{25};

/// GPIO wired to the elevation servo's feedback line (yellow).
inline constexpr int EL_FEEDBACK_GPIO{26};

/// GPIO wired to the I2C bus's data line (SDA).
inline constexpr int I2C_SDA_GPIO{21};

/// GPIO wired to the I2C bus's clock line (SCL).
inline constexpr int I2C_SCL_GPIO{22};

/// Control loop rate, in Hz.
inline constexpr uint32_t LOOP_HZ{100};

/// Control loop period.
inline constexpr TickType_t LOOP_PERIOD{pdMS_TO_TICKS(1000 / LOOP_HZ)};

/// The bench servo; the firmware's ungeared axis, measured on the servo bench (servo/README.md).
inline constexpr core::AxisConfig_t AXIS_CONFIG{core::DEFAULT_AXIS_CONFIG};

/// Shaper settle tolerance: the hold band.
inline constexpr core::ShaperConfig_t SHAPER_CONFIG{core::DEFAULT_SHAPER_CONFIG};

/// The firmware's defaults with a bare servo on every axis: the benches have no gears.
inline constexpr core::Config_t CONFIG{
    []
    {
      core::Config_t config{core::DEFAULT_CONFIG};
      config.control.axes = {AXIS_CONFIG, AXIS_CONFIG, AXIS_CONFIG};
      config.control.shapers = {SHAPER_CONFIG, SHAPER_CONFIG, SHAPER_CONFIG};
      return config;
    }()};

/// One bench servo's drivers.
struct ServoDrivers
{
  esp32::McpwmPwmOutput& pwm;        ///< Control line.
  esp32::McpwmPulseCapture& capture; ///< Feedback line.
};

/// Both bench servos' drivers.
struct BenchServos
{
  ServoDrivers az; ///< Azimuth servo, on AZ_CONTROL_GPIO / AZ_FEEDBACK_GPIO.
  ServoDrivers el; ///< Elevation servo, on EL_CONTROL_GPIO / EL_FEEDBACK_GPIO.
};

/// Create and start both servos' drivers on MCPWM group 0, sharing the group's one capture
/// timer. Call once; aborts on a driver error.
///
/// @return the drivers, which live for the whole program.
BenchServos startServoDrivers();

/// The telescope clock.
///
/// @return µs since boot.
uint64_t nowUs();

} // namespace bench
