/// @file
/// The sky over the simulated telescope: what its camera can see, as told by a `sky` command.

#pragma once

#include <mutex>
#include <optional>
#include <utility>
#include <vector>

namespace sim
{

/// A bright round thing in the sky.
struct SkyTarget_t
{
  double azDeg{};       ///< Azimuth, clockwise from true north, in degrees.
  double elDeg{};       ///< Elevation above the horizon, in degrees.
  double diameterDeg{}; ///< Apparent diameter, in degrees; 0 for a star. Not below 0.
  /// Level of its surface in auto exposure, before blur. It may be above 255, the brightest a
  /// pixel shows, as an overexposed planet's is. Not below 0.
  double level{};
};

/// What is in the sky now. Thread-safe.
class Sky
{
public:
  /// Replace everything in the sky.
  ///
  /// @param[in] targets what is there from now on.
  void set(std::vector<SkyTarget_t> targets)
  {
    const std::scoped_lock lock{m_mutex};
    m_targets = std::move(targets);
  }

  /// @return what is in the sky, or none if nobody has said.
  [[nodiscard]] std::optional<std::vector<SkyTarget_t>> targets() const
  {
    const std::scoped_lock lock{m_mutex};
    return m_targets;
  }

private:
  mutable std::mutex m_mutex;                        ///< Guards `m_targets`.
  std::optional<std::vector<SkyTarget_t>> m_targets; ///< What is there, once told.
};

} // namespace sim
