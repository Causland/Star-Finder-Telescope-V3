/// @file
/// The simulated telescope clock.

#include "sim/clock.hpp"

namespace sim
{

Clock::Clock() : m_start{std::chrono::steady_clock::now()} {}

uint64_t Clock::nowUs() const
{
  return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::microseconds>(
                                   std::chrono::steady_clock::now() - m_start)
                                   .count());
}

std::chrono::steady_clock::time_point Clock::at(uint64_t us) const
{
  return m_start + std::chrono::microseconds{us};
}

} // namespace sim
