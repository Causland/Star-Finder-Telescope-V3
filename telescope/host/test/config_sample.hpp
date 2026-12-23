/// @file
/// Valid configurations, for tests.

#pragma once

#include "core/axis/axis.hpp"
#include "core/config/config.hpp"
#include "core/control/control_loop.hpp"

namespace test
{

/// A valid configuration: the design table's defaults, the same servo on every axis.
///
/// @return the configuration.
inline core::Config_t validConfig()
{
  constexpr core::AxisConfig_t AXIS{
      .feedback = {.dutyMin = 0.029,
                   .dutyMax = 0.971,
                   .periodMinUs = 950,
                   .periodMaxUs = 1250,
                   .staleTimeoutUs = 60'000,
                   .maxShaftSpeedDps = 900.0},
      .pid = {.kP = 0.01, .kD = 0.0005, .integralLimit = 0.2, .derivativeFilterUs = 20'000},
      .output = {.centerUs = 1506,
                 .deadbandUs = 30,
                 .maxOffsetUs = 220,
                 .minSpeedDps = 45.0,
                 .maxSpeedDps = 710.0},
      .gearRatio = 1.0,
      .reversed = false,
      .holdBandDeg = 3.0,
  };
  constexpr core::ShaperConfig_t SHAPER{.settleToleranceDeg = 3.0};
  return {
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
                  .axes = {AXIS, AXIS, AXIS},
                  .shapers = {SHAPER, SHAPER, SHAPER}},
      .network = {.telemetryRateHz = 10.0F, .linkSilenceTimeoutUs = 3'000'000},
      .gps = {.staleTimeoutUs = 5'000'000},
      .logForwarder = {.minLevel = starfinder_LogLevel_LOG_LEVEL_INFO, .linesPerStep = 16},
  };
}

/// A valid configuration in which every value differs from `validConfig()`'s.
///
/// @return the configuration.
inline core::Config_t otherConfig()
{
  constexpr core::AxisConfig_t AXIS{
      .feedback = {.dutyMin = 0.03,
                   .dutyMax = 0.97,
                   .periodMinUs = 960,
                   .periodMaxUs = 1240,
                   .staleTimeoutUs = 70'000,
                   .maxShaftSpeedDps = 800.0},
      .pid = {.kP = 0.02,
              .kI = 0.001,
              .kD = 0.001,
              .integralLimit = 0.3,
              .derivativeFilterUs = 30'000},
      .output = {.centerUs = 1500,
                 .deadbandUs = 20,
                 .maxOffsetUs = 200,
                 .minSpeedDps = 40.0,
                 .maxSpeedDps = 700.0},
      .gearRatio = 2.0,
      .reversed = true,
      .holdBandDeg = 2.0,
  };
  constexpr core::ShaperConfig_t SHAPER{.settleToleranceDeg = 4.0};
  return {
      .control = {.supervisor = {.horizonLimitDeg = 12.0,
                                 .horizonHysteresisDeg = 3.0,
                                 .caps = {{{.maxRateDps = 80.0, .maxAccelDps2 = 170.0},
                                           {.maxRateDps = 25.0, .maxAccelDps2 = 50.0},
                                           {.maxRateDps = 25.0, .maxAccelDps2 = 50.0}}},
                                 .imuImplausibleTimeoutUs = 400'000,
                                 .settleTimeoutUs = 6'000'000},
                  .imu = {.gravityToleranceG = 0.15,
                          .filterTimeConstantUs = 150'000,
                          .staleTimeoutUs = 300'000},
                  .axes = {AXIS, AXIS, AXIS},
                  .shapers = {SHAPER, SHAPER, SHAPER}},
      .network = {.telemetryRateHz = 20.0F, .linkSilenceTimeoutUs = 4'000'000},
      .gps = {.staleTimeoutUs = 6'000'000},
      .logForwarder = {.minLevel = starfinder_LogLevel_LOG_LEVEL_DEBUG, .linesPerStep = 32},
  };
}

} // namespace test
