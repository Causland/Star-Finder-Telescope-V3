/// @file
/// Shared test fake for core::LogSource.

#pragma once

#include "core/hw/log_source.hpp"

#include <algorithm>
#include <deque>

namespace test
{

/// Hands out the lines the test added, oldest first, and reports the lost count the test set.
class FakeLogSource final : public core::LogSource
{
public:
  /// Take up to `out.size()` queued lines.
  ///
  /// @param[out] out where to put the lines.
  /// @return how many lines were written.
  std::size_t drain(std::span<core::LogLine_t> out) override
  {
    const std::size_t n = std::min(out.size(), m_lines.size());
    for (std::size_t i = 0; i < n; ++i)
    {
      out[i] = m_lines.front();
      m_lines.pop_front();
    }
    return n;
  }

  /// @return the value set by `setLost`.
  [[nodiscard]] uint32_t lost() const override { return m_lost; }

  /// Queue a line for the next `drain`.
  ///
  /// @param[in] line the line.
  void add(const core::LogLine_t& line) { m_lines.push_back(line); }

  /// Set the value `lost()` returns.
  ///
  /// @param[in] lost lines the hook could not buffer.
  void setLost(uint32_t lost) { m_lost = lost; }

private:
  std::deque<core::LogLine_t> m_lines; ///< Lines waiting to be drained.
  uint32_t m_lost{};                   ///< Value returned by `lost()`.
};

} // namespace test
