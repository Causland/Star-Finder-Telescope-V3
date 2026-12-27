/// @file
/// The simulator's scenario: the simulated hardware's parameters and the timed fault events,
/// from the defaults and a scenario file.

#pragma once

#include "sim/gps_stream.hpp"
#include "sim/imu.hpp"
#include "sim/key_value_file.hpp"
#include "sim/mount.hpp"
#include "sim/sim_camera.hpp"
#include "sim/sim_command.hpp"

#include <cstdint>
#include <expected>
#include <vector>

namespace sim
{

/// A runtime command applied at a telescope time.
struct ScenarioEvent_t
{
  uint64_t atUs{};    ///< When to apply it: once the telescope time reaches this, in µs.
  SimCommand command; ///< What to apply.
};

/// Everything a scenario sets.
struct Scenario_t
{
  MountParams_t mount;                 ///< The mount.
  ImuParams_t imu;                     ///< The IMU and the base's orientation.
  GpsParams_t gps;                     ///< The GPS receiver and the site.
  CameraParams_t camera;               ///< The camera's focus and noise.
  std::vector<ScenarioEvent_t> events; ///< Timed commands, in time order.
};

/// The scenario `telescope-sim` runs without a scenario file.
///
/// The mount: servos as the bench servo (`ServoParams_t`'s defaults match the firmware's
/// default calibration), with azimuth and elevation geared 6:1. Elevation starts at 45°, clear
/// of the IMU horizon limit (10°); its low switch, at -7°, is the mechanical backstop below that
/// limit, with the hard stop at -10°; the high switch is at 82°, with the stop 3° past it. 3°
/// covers the coast after the firmware stops at a switch: at the 30 °/s elevation cap, under 2°
/// with a 10 ms tick and the servo's 40 ms lag.
/// Focus has 400° of travel, starts in the middle, and has a switch 10° inside each stop.
/// Azimuth turns without limit.
///
/// The IMU: a level base whose azimuth zero points 20° east of true north, the Earth's field of
/// a mid-latitude site, a small hard-iron offset (the servo magnets), and small noise.
///
/// The GPS: a generic mid-latitude site, first fix 5 s after startup. No events.
///
/// The camera: sharpest at a focus of 40°, so a picture starts out blurred; no noise.
/// Its picture is 2.4° wide, mirrored, with the tube's up side up.
///
/// @return the default scenario.
[[nodiscard]] Scenario_t defaultScenario();

/// Override a scenario's fields with a scenario file's entries.
///
/// Sections and keys are listed in telescope/README.md ("Scenario file"). A key given more than
/// once takes its last value, except `events.at`, which adds an event each time.
///
/// @param[in] scenario the scenario to start from.
/// @param[in] entries the file's entries, from `parseKeyValues`.
///
/// @return the scenario with the entries applied and its events in time order, or the first
///         entry that is not understood, with its line.
[[nodiscard]] std::expected<Scenario_t, KeyValueError_t>
applyKeyValues(Scenario_t scenario, const std::vector<KeyValue_t>& entries);

} // namespace sim
