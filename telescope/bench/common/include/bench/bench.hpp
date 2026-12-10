/// @file
/// The bench servos' wiring, measured configuration, and drivers, shared by the bench apps.

#pragma once

#include "core/axis/axis.hpp"
#include "core/setpoint/shaper.hpp"
#include "esp32/mcpwm_pulse_capture.hpp"
#include "esp32/mcpwm_pwm_output.hpp"

#include <driver/i2c_master.h>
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

/// The bench servo: bare shaft (gear ratio 1), datasheet calibration, and the PD gains,
/// speed curve, and hold band measured on the servo bench (servo/README.md).
inline constexpr core::AxisConfig_t AXIS_CONFIG{
    .feedback = {.dutyMin = 0.029,
                 .dutyMax = 0.971,
                 .periodMinUs = 950,
                 .periodMaxUs = 1250,
                 .staleTimeoutUs = 20'000,
                 .maxShaftSpeedDps = 900.0},
    .pid = {.kP = 0.01, .kD = 0.0005, .integralLimit = 0.2, .derivativeFilterUs = 20'000},
    // No motion from 1478 to 1534 µs; ≈ 45°/s just past the deadband, rising ≈ 3.5°/s per
    // µs (≈ 710°/s at the 220 µs offset).
    .output = {.centerUs = 1506,
               .deadbandUs = 30,
               .maxOffsetUs = 220,
               .minSpeedDps = 45.0,
               .maxSpeedDps = 710.0},
    .gearRatio = 1.0,
    .reversed = false,
    .holdBandDeg = 3.0,
};

/// Shaper settle tolerance: the hold band.
inline constexpr core::ShaperConfig_t SHAPER_CONFIG{.settleToleranceDeg = AXIS_CONFIG.holdBandDeg};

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

/// Create the I2C master bus on port 0, with the internal pull-ups. Call once; aborts on a
/// driver error.
///
/// @return the bus, which lives for the whole program.
i2c_master_bus_handle_t startI2cBus();

/// The telescope clock.
///
/// @return µs since boot.
uint64_t nowUs();

} // namespace bench
