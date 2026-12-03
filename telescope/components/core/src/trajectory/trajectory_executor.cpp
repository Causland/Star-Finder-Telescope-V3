/// @file
/// Trajectory buffer with splice, rolling window, and linear interpolation.

#include "core/trajectory/trajectory_executor.hpp"

#include <cstddef>
#include <cstdint>
#include <expected>
#include <optional>
#include <span>

namespace core
{
namespace
{
/// The angles of one point.
///
/// @param[in] point the point.
///
/// @return its az/el.
AzEl_t anglesOf(const TrajectoryPoint_t& point)
{
  return {.azDeg = point.azDeg, .elDeg = point.elDeg};
}

/// Interpolate linearly between two points; the one place the interpolation method lives.
///
/// @details
/// The fraction comes from differences of the integer times, never from absolute times
/// as `double`, so it stays exact over the whole `uint64_t` range (a `double` holds every
/// integer only up to 2^53).
///
/// @param[in] p0 the segment's start point.
/// @param[in] p1 the segment's end point; `p0.tUs ≤ nowUs < p1.tUs`.
/// @param[in] nowUs the current telescope time, in µs.
///
/// @return the interpolated angles.
AzEl_t interpolate(const TrajectoryPoint_t& p0, const TrajectoryPoint_t& p1, uint64_t nowUs)
{
  const double fraction{static_cast<double>(nowUs - p0.tUs) / static_cast<double>(p1.tUs - p0.tUs)};
  return {.azDeg = p0.azDeg + (fraction * (p1.azDeg - p0.azDeg)),
          .elDeg = p0.elDeg + (fraction * (p1.elDeg - p0.elDeg))};
}
} // namespace

/// @details
/// Check order: `POINT_IN_PAST`, `OUT_OF_ORDER`, `ID_MISMATCH`, then `BUFFER_FULL`; the
/// first failing check is the reason, and a rejected batch changes nothing except the
/// past segments already dropped. An empty batch is accepted and changes nothing.
///
/// Splice and anchor (D31, generalized): an append never changes `setpoint(now)`.
/// *Kept* points are the buffered ones with `t` before the batch's first `t`; later ones
/// are replaced. If the last kept point is before `now`, the setpoint at `now` came from
/// a segment the splice cuts (D31), or from holding the last point after the end, so the
/// anchor `{now, old setpoint(now)}` is inserted between the kept points and the batch.
/// No anchor when the last kept point is at or after `now` (the setpoint there is
/// unaffected) or when nothing is kept (the batch replaces the whole buffer). The anchor
/// counts toward capacity.
// NOLINTNEXTLINE(bugprone-easily-swappable-parameters): time and id have unit-named params.
RequestResult TrajectoryExecutor::append(uint64_t nowUs, uint32_t id,
                                         std::span<const TrajectoryPoint_t> points)
{
  dropPast(nowUs);
  if (points.empty())
  {
    return {};
  }

  for (const TrajectoryPoint_t& point : points)
  {
    if (point.tUs <= nowUs)
    {
      return std::unexpected{RejectReason::POINT_IN_PAST};
    }
  }
  for (std::size_t i{1}; i < points.size(); ++i)
  {
    if (points[i].tUs <= points[i - 1].tUs)
    {
      return std::unexpected{RejectReason::OUT_OF_ORDER};
    }
  }
  if (m_count > 0 && id != m_id)
  {
    return std::unexpected{RejectReason::ID_MISMATCH};
  }

  const std::optional<AzEl_t> held{current(nowUs)};
  std::size_t kept{};
  while (kept < m_count && at(kept).tUs < points.front().tUs)
  {
    ++kept;
  }
  const bool anchor{kept > 0 && at(kept - 1).tUs < nowUs};
  if (kept + (anchor ? 1U : 0U) + points.size() > TRAJECTORY_CAPACITY)
  {
    return std::unexpected{RejectReason::BUFFER_FULL};
  }

  m_count = kept;
  if (anchor && held)
  {
    push({.tUs = nowUs, .azDeg = held->azDeg, .elDeg = held->elDeg});
  }
  for (const TrajectoryPoint_t& point : points)
  {
    push(point);
  }
  m_id = id;
  return {};
}

void TrajectoryExecutor::clear()
{
  m_head = 0;
  m_count = 0;
  m_id = 0;
  m_pointsPassed = 0;
}

std::optional<AzEl_t> TrajectoryExecutor::setpoint(uint64_t nowUs)
{
  dropPast(nowUs);
  return current(nowUs);
}

bool TrajectoryExecutor::empty() const
{
  return m_count == 0;
}

/// @details
/// Computed from `nowUs` rather than stored, so the supervisor, which steps before the
/// tick asks for the setpoint, sees this tick's value.
bool TrajectoryExecutor::endReached(uint64_t nowUs) const
{
  return m_count > 0 && nowUs >= lastPointUs();
}

uint64_t TrajectoryExecutor::lastPointUs() const
{
  return m_count > 0 ? at(m_count - 1).tUs : 0;
}

TrajectorySnapshot_t TrajectoryExecutor::snapshot(uint64_t nowUs) const
{
  if (m_count == 0)
  {
    return {};
  }
  return {.id = m_id,
          .buffered = static_cast<uint32_t>(m_count),
          .index = m_pointsPassed,
          .timeToEndUs = static_cast<int64_t>(lastPointUs()) - static_cast<int64_t>(nowUs)};
}

void TrajectoryExecutor::dropPast(uint64_t nowUs)
{
  while (m_count >= 2 && at(1).tUs <= nowUs)
  {
    m_head = (m_head + 1) % TRAJECTORY_CAPACITY;
    --m_count;
    ++m_pointsPassed;
  }
}

std::optional<AzEl_t> TrajectoryExecutor::current(uint64_t nowUs) const
{
  if (m_count == 0)
  {
    return std::nullopt;
  }
  if (nowUs <= at(0).tUs)
  {
    return anglesOf(at(0));
  }
  if (nowUs >= lastPointUs())
  {
    return anglesOf(at(m_count - 1));
  }
  std::size_t i{};
  while (at(i + 1).tUs <= nowUs)
  {
    ++i;
  }
  return interpolate(at(i), at(i + 1), nowUs);
}

const TrajectoryPoint_t& TrajectoryExecutor::at(std::size_t i) const
{
  return m_points.at((m_head + i) % TRAJECTORY_CAPACITY);
}

void TrajectoryExecutor::push(const TrajectoryPoint_t& point)
{
  m_points.at((m_head + m_count) % TRAJECTORY_CAPACITY) = point;
  ++m_count;
}

} // namespace core
