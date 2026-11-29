/// @file
/// Builds the PulseCapture samples a Parallax Feedback 360 would produce, for tests.

#pragma once

#include "core/hw/pulse_capture.hpp"

#include <cmath>
#include <cstdint>

namespace test
{

/// Feedback period used by every built sample, in µs (the Feedback 360 runs at ≈ 910 Hz).
constexpr uint32_t FEEDBACK_PERIOD_US{1100};

/// Datasheet duty cycle at the end of a turn.
constexpr double FEEDBACK_DUTY_MIN{0.029};

/// Datasheet duty cycle at the start of a turn.
constexpr double FEEDBACK_DUTY_MAX{0.971};

/// Sample for a shaft at `shaftDeg` within one turn, with its falling edge at `atUs`.
///
/// The duty cycle falls as the shaft angle rises (see core::ShaftUnwrapper). The high time
/// is rounded to whole µs, so the angle read back is within about 0.35° of `shaftDeg`.
///
/// @param[in] shaftDeg the shaft angle, in [0, 360) degrees.
/// @param[in] atUs the telescope time of the falling edge, in µs.
///
/// @return the sample.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): test helper; units are in the names.
inline core::PulseSample_t feedback360Sample(double shaftDeg, uint64_t atUs)
{
  const double duty{FEEDBACK_DUTY_MAX -
                    ((shaftDeg / 360.0) * (FEEDBACK_DUTY_MAX - FEEDBACK_DUTY_MIN))};
  return {.highUs = static_cast<uint32_t>(std::lround(duty * FEEDBACK_PERIOD_US)),
          .periodUs = FEEDBACK_PERIOD_US,
          .atUs = atUs};
}

} // namespace test
