/// @file
/// The simulated telescope clock: real time since the simulator started.

#pragma once

#include "sim/time_source.hpp"

#include <chrono>
#include <cstdint>

namespace sim
{

/// Telescope time for the simulator: µs of the host's steady clock since construction, as
/// `esp_timer_get_time` gives µs since boot on the ESP32. Thread-safe.
class Clock final : public TimeSource
{
public:
  /// Start the clock at 0.
  Clock();
  Clock(const Clock&) = delete;
  Clock& operator=(const Clock&) = delete;
  Clock(Clock&&) = delete;
  Clock& operator=(Clock&&) = delete;
  ~Clock() = default;

  /// @return µs since the clock started.
  [[nodiscard]] uint64_t nowUs() const override;

  /// @param[in] us a telescope time, in µs.
  /// @return the steady-clock time point of that telescope time.
  [[nodiscard]] std::chrono::steady_clock::time_point at(uint64_t us) const;

private:
  std::chrono::steady_clock::time_point m_start; ///< Telescope time 0.
};

} // namespace sim
