/// @file
/// The firmware's default configuration, used when nothing valid is stored. The simulator
/// boots from it too.

#pragma once

#include "core/axis/axis.hpp"
#include "core/config/config.hpp"
#include "core/setpoint/shaper.hpp"

namespace core
{

/// An axis on the servo's bare shaft (gear ratio 1), as the focus and the bench servos are:
/// datasheet calibration, and the PD gains, speed curve, and hold band measured on the servo
/// bench (bench/servo/README.md). Provisional.
inline constexpr AxisConfig_t DEFAULT_AXIS_CONFIG{
    .feedback = {.dutyMin = 0.029,
                 .dutyMax = 0.971,
                 .periodMinUs = 950,
                 .periodMaxUs = 1250,
                 .staleTimeoutUs = 60'000,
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

/// Shaper settle tolerance of an ungeared axis: the hold band.
inline constexpr ShaperConfig_t DEFAULT_SHAPER_CONFIG{.settleToleranceDeg =
                                                          DEFAULT_AXIS_CONFIG.holdBandDeg};

/// Azimuth and elevation: the same servo through the mount's 15 and 90 tooth gears, 6:1. The
/// hold band is above the ±0.33° of axis (±2° at the shaft) that the servo hunts.
inline constexpr AxisConfig_t GEARED_AXIS_CONFIG{[]
                                                 {
                                                   AxisConfig_t config{DEFAULT_AXIS_CONFIG};
                                                   config.gearRatio = 6.0;
                                                   config.holdBandDeg = 0.4;
                                                   return config;
                                                 }()};

/// Shaper settle tolerance of a geared axis: the hold band.
inline constexpr ShaperConfig_t GEARED_SHAPER_CONFIG{.settleToleranceDeg =
                                                         GEARED_AXIS_CONFIG.holdBandDeg};

/// Every tunable's default: the real mount's gears, and bench values (provisional).
inline constexpr Config_t DEFAULT_CONFIG{
    .control = {.supervisor = {.horizonLimitDeg = 10.0,
                               .horizonHysteresisDeg = 2.0,
                               .caps = {{{.maxRateDps = 90.0, .maxAccelDps2 = 180.0},
                                         {.maxRateDps = 30.0, .maxAccelDps2 = 60.0},
                                         {.maxRateDps = 30.0, .maxAccelDps2 = 60.0}}},
                               .imuImplausibleTimeoutUs = 500'000,
                               .settleTimeoutUs = 5'000'000},
                .imu = {.gravityToleranceG = 0.1,
                        .filterTimeConstantUs = 100'000,
                        .staleTimeoutUs = 200'000},
                .axes = {GEARED_AXIS_CONFIG, GEARED_AXIS_CONFIG, DEFAULT_AXIS_CONFIG},
                .shapers = {GEARED_SHAPER_CONFIG, GEARED_SHAPER_CONFIG, DEFAULT_SHAPER_CONFIG}},
    .network = {.telemetryRateHz = 10.0F, .linkSilenceTimeoutUs = 3'000'000},
    .gps = {.staleTimeoutUs = 5'000'000},
    .logForwarder = {.minLevel = starfinder_LogLevel_LOG_LEVEL_INFO, .linesPerStep = 16},
};

} // namespace core
