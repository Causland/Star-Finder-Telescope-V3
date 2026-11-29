/// @file
/// Conversions for telescope clock durations.

#pragma once

#include <cstdint>

namespace core
{

/// Convert a duration of the telescope clock to seconds, for rate and time-step maths.
///
/// @param[in] durationUs the duration, in µs.
///
/// @return the duration, in seconds.
[[nodiscard]] constexpr double usToSec(uint64_t durationUs)
{
  return static_cast<double>(durationUs) / 1e6;
}

} // namespace core
