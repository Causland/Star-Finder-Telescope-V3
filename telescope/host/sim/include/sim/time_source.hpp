/// @file
/// Where the simulated hardware reads telescope time.

#pragma once

#include <cstdint>

namespace sim
{

/// The telescope time the simulated hardware stamps its calls with: `sim::Clock` in the
/// simulator, or a time a test advances by hand.
class TimeSource
{
public:
  TimeSource() = default;
  TimeSource(const TimeSource&) = delete;
  TimeSource& operator=(const TimeSource&) = delete;
  TimeSource(TimeSource&&) = delete;
  TimeSource& operator=(TimeSource&&) = delete;

  /// @return the telescope time, in µs; never decreases. Thread-safe.
  [[nodiscard]] virtual uint64_t nowUs() const = 0;

protected:
  ~TimeSource() = default;
};

} // namespace sim
