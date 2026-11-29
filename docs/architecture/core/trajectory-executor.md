# Trajectory Executor

Part of the [application core](00-overview.md).

## Responsibility

Holds the uploaded trajectory (`TrajectoryPoint_t`s in telescope clock and axis angles)
and, each tick, gives the az/el setpoint for `now` by interpolating between points.
Accepts appended points while running, so the ground station can keep a rolling
window buffered, and can replace the future part of the buffer without stopping
(used for centering by re-plan, D26).

It does not decide when it runs (the [safety supervisor](safety-supervisor.md)
owns the mode), does not limit rates (the [shaper](setpoint-sources.md) does), and
knows nothing about the sky, the horizon, or UTC.

## Owned state

- Fixed-capacity ring buffer of `TrajectoryPoint_t {t, az, el}`.
- Trajectory `id` of the buffered points.
- Read position (index of the segment containing `now`) and whether the end has
  been reached.
- Its `ConfigSection`: interpolation method if made selectable (see Methodology).

## Contract

**Operations** (called by the [control loop](control-loop.md) when draining intents
and during the tick):

- `append(now, id, points) → IntentResult` for `TrajectoryAppend`. Buffered points
  at or after the batch's first `t` are replaced by the batch (a **splice**); with a
  first `t` after the last buffered point this is a plain append. When `now` lies
  inside a segment whose end point the splice replaces, an **anchor** point
  `{now, setpoint(now)}`, computed from the old points, is inserted before the batch
  (D31).
- `clear()` when the mode leaves Trajectory (abort, end, fault, link-loss end) and on
  entering Fault or Updating. Called by the control loop after the supervisor step.
- `setpoint(now) → {az, el} | none`:
  - before the first point: the first point's angles (the shaper slews there);
  - between two points: interpolated;
  - after the last point: the last point's angles, and the end flag is set;
  - empty buffer: none.

**Inputs:**

| Input | Source |
| --- | --- |
| `TrajectoryAppend` intent | [command dispatcher](command-dispatcher.md) via the intent queue |
| Mode changes that clear the buffer | supervisor outputs, applied by the control loop |
| `now` | control loop |

**Outputs:**

| Output | Consumer |
| --- | --- |
| az/el target | [shaper](setpoint-sources.md) in Trajectory mode |
| `endReached` | [supervisor](safety-supervisor.md) (with "settled", ends the trajectory) |
| `IntentResult` | dispatcher, as the `TrajectoryAppend` response |

**Snapshot:** `TrajectorySnapshot_t {id, buffered, index, timeToEnd}`.

## Invariants

- Buffered points are strictly increasing in `t`.
- An append is accepted or rejected **as a whole**. It is rejected with a reason when:
  - any point has `t ≤ now` (`point in the past`);
  - points within the batch are not strictly increasing (`out of order`);
  - the buffer after the splice, anchor included, would exceed capacity
    (`buffer full`);
  - `id` differs from the buffered `id` while the buffer is not empty
    (`id mismatch`). An empty buffer takes the new `id`.
- No limit check on angles at upload. The horizon is enforced at runtime by the
  supervisor's permit; elevation ends by limit switches (D25).
- Points whose segment is fully in the past are dropped, freeing capacity for the
  rolling window.
- **Horizon during a trajectory:** time keeps advancing and `setpoint(now)` keeps
  following the points whatever the permits are. While elevation is blocked at the
  horizon, azimuth continues. When the block clears, the shaper brings elevation back
  to the setpoint within the rate and acceleration caps.
- A splice never changes the setpoint at `now`: points before the batch's first `t`
  are kept, and the anchor holds the running segment's current value. From there
  the path bends toward the new points; the shaper still applies its caps.
- The buffer never outlives a trajectory: it is cleared when the mode leaves
  Trajectory and on entering Fault or Updating, so a later `StartTrajectory` cannot
  resume stale points and a new `id` is always accepted afterwards. Points uploaded
  in Hold or Manual before `StartTrajectory` are kept.
- Ending: `endReached` alone does not end the trajectory. The supervisor ends it when
  `endReached` and both az/el shapers report settled, so a go-to (a single point)
  finishes its slew before Hold turns the outputs off; or when the settle timeout
  after the last point expires, so a point that cannot be reached (below the horizon,
  stalled axis) still ends in Hold.

## Variation points

- **Interpolation** (linear today, possibly cubic/Hermite): one function
  `interpolate(p0, p1, now)`; no other part changes.
- **Point content.** Adding velocities per point (for Hermite) adds a field and
  changes `interpolate`, not the buffer rules.
- **Capacity.** A compile-time constant. Its size × the ground station's point step
  sets how long tracking survives link loss
  ([05](../05-pointing-and-time.md#trajectories)).

## Methodology

- Ring buffer over a fixed array; no heap.
- Proposed: linear interpolation first. With points seconds apart, the tracking
  error from linear segments is far below the IMU pointing error. Cubic is the
  upgrade if testing shows a visible kink at segment boundaries.
- `timeToEnd = last.t − now`, reported so the ground station knows when to append.

## Testing

**Unit:** pure tests with scripted `now`, no fakes:

- every rejection reason, including a batch where only the last point is bad (whole
  batch rejected, buffer unchanged);
- splice: a batch starting inside the buffer replaces the later points and keeps
  the earlier ones;
- splice anchor: points `{100, 0°}`, `{110, 10°}`, `now = 104` (setpoint 4°); a batch
  `{110, 20°}` gives setpoint 4° at 104 (not 8°) and 20° at 110; a batch starting
  after the running segment adds no anchor;
- interpolation at, between, before, and after points;
- rolling: append while running, old segments drop, capacity frees;
- `clear()` empties the buffer and resets `id`; a new `id` is accepted afterwards;
- end flag after the last point; single-point go-to.

**SIL only:** rolling upload from `ground-core` while tracking, and link drop with
buffer run-out ([06](../06-testing-and-simulation.md)).

**Bench only:** nothing.
