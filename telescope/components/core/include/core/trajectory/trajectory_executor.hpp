/// @file
/// The trajectory executor: buffers uploaded trajectory points and interpolates them.

#pragma once

#include "core/reject_reason.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace core
{

/// Most trajectory points the executor buffers, anchor included.
inline constexpr std::size_t TRAJECTORY_CAPACITY{256};

/// One trajectory point: axis angles at a telescope time.
struct TrajectoryPoint_t
{
  uint64_t tUs{}; ///< Telescope time of the point, in µs.
  double azDeg{}; ///< Azimuth axis angle, in multi-turn degrees.
  double elDeg{}; ///< Elevation axis angle, in degrees.
};

/// An az/el axis target.
struct AzEl_t
{
  double azDeg{}; ///< Azimuth axis angle, in multi-turn degrees.
  double elDeg{}; ///< Elevation axis angle, in degrees.
};

/// The executor's state for telemetry.
struct TrajectorySnapshot_t
{
  uint32_t id{};         ///< Trajectory id of the buffered points; 0 when empty.
  uint32_t buffered{};   ///< Number of buffered points.
  uint32_t index{};      ///< Points passed (dropped) since the trajectory began.
  int64_t timeToEndUs{}; ///< Last point's time minus now, in µs; negative past the end.
};

/// Holds the uploaded trajectory and gives the interpolated az/el setpoint for `now`.
///
/// A pure class (docs/architecture/core/trajectory-executor.md): a fixed-capacity ring
/// buffer of points, strictly increasing in time. Appends are validated as a whole and
/// spliced into the buffer without changing the setpoint at `now`. Segments fully in the
/// past are dropped to free capacity for the rolling window. It does no I/O, reads no
/// clock, and does not allocate.
class TrajectoryExecutor
{
public:
  /// Append or splice a batch of points (a `TrajectoryAppend` intent).
  ///
  /// Drops past segments first. Buffered points at or after the batch's first time are
  /// replaced by the batch; an anchor keeps the setpoint at `nowUs` unchanged. A rejected
  /// batch changes nothing but the dropped past segments.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  /// @param[in] id the batch's trajectory id; must match the buffered id unless empty.
  /// @param[in] points the batch, strictly increasing in time, all after `nowUs`.
  ///
  /// @return accepted, or the first failing check: `POINT_IN_PAST`, `OUT_OF_ORDER`,
  ///         `ID_MISMATCH`, `BUFFER_FULL`.
  [[nodiscard]] RequestResult append(uint64_t nowUs, uint32_t id,
                                     std::span<const TrajectoryPoint_t> points);

  /// Empty the buffer and reset the id and the points-passed count.
  void clear();

  /// The interpolated az/el target for `nowUs`. Drops past segments first.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  ///
  /// @return the first point's angles before it, the last point's after it, linear
  ///         between, or none when the buffer is empty.
  [[nodiscard]] std::optional<AzEl_t> setpoint(uint64_t nowUs);

  /// Whether the buffer holds no points.
  ///
  /// @return true when empty.
  [[nodiscard]] bool empty() const;

  /// Whether `nowUs` is at or past the last buffered point.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  ///
  /// @return true when not empty and `nowUs ≥` the last point's time.
  [[nodiscard]] bool endReached(uint64_t nowUs) const;

  /// The time of the last buffered point.
  ///
  /// @return the time, in µs, or 0 when empty.
  [[nodiscard]] uint64_t lastPointUs() const;

  /// The executor's state for telemetry.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  ///
  /// @return the snapshot; all zero when empty.
  [[nodiscard]] TrajectorySnapshot_t snapshot(uint64_t nowUs) const;

private:
  /// Drop front points whose segment is fully in the past; never the last point.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  void dropPast(uint64_t nowUs);

  /// The setpoint for `nowUs` from the buffer as it stands, without dropping.
  ///
  /// @param[in] nowUs the current telescope time, in µs.
  ///
  /// @return the setpoint, or none when empty.
  [[nodiscard]] std::optional<AzEl_t> current(uint64_t nowUs) const;

  /// A buffered point by position from the front.
  ///
  /// @param[in] i the position, below `m_count`.
  ///
  /// @return the point.
  [[nodiscard]] const TrajectoryPoint_t& at(std::size_t i) const;

  /// Add a point at the back; the caller has checked capacity.
  ///
  /// @param[in] point the point.
  void push(const TrajectoryPoint_t& point);

  std::array<TrajectoryPoint_t, TRAJECTORY_CAPACITY> m_points; ///< Ring buffer storage.
  std::size_t m_head{};      ///< Storage index of the front point.
  std::size_t m_count{};     ///< Number of buffered points.
  uint32_t m_id{};           ///< Trajectory id of the buffered points.
  uint32_t m_pointsPassed{}; ///< Points dropped since the trajectory began.
};

} // namespace core
