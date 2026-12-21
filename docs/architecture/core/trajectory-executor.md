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

- Fixed-capacity ring buffer of `TrajectoryPoint_t {t, az, el}`, capacity
  `TRAJECTORY_CAPACITY` = 256 points (6 KB; ~4 min of tracking at a 1 s point step,
  ~21 min at 5 s).
- Trajectory `id` of the buffered points.
- Points passed: the number of points dropped since the trajectory `id` began.
- No `ConfigSection`: interpolation is linear only. One would hold the interpolation
  method if it became selectable (see Methodology).

## Contract

**Operations** (called by the [control loop](control-loop.md) when draining intents
and during the tick):

- `append(now, id, points) → IntentResult` for `TrajectoryAppend`. Drops past
  segments first. Buffered points at or after the batch's first `t` are replaced by
  the batch (a **splice**); with a first `t` after the last buffered point this is a
  plain append. The *kept* points are those with `t` before the batch's first `t`.
  If the last kept point is before `now`, an **anchor** point `{now, setpoint(now)}`,
  computed from the old points, is inserted between the kept points and the batch.
  This covers a splice that replaces the running segment's end point (D31) and an
  append after the end was reached, where the setpoint holds the last point. There is
  no anchor when the last kept point is at or after `now`, or when nothing is kept.
- `clear()` when the mode leaves Trajectory (abort, end, fault, link-loss end), on
  entering Fault or Updating, and on an abort in any mode. Called by the control loop after the supervisor step.
- `setpoint(now) → {az, el} | none`, after dropping past segments:
  - before the first point: the first point's angles (the shaper slews there);
  - between two points: interpolated;
  - at or after the last point: the last point's angles;
  - empty buffer: none.
- `endReached(now)`: the buffer is not empty and `now ≥ last.t`. Computed from `now`,
  not stored, so the supervisor (tick step 3, before the setpoint in step 5) sees
  this tick's value.
- `empty()`, `lastPointUs()` (0 when empty): inputs to the supervisor.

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

**Snapshot:** `TrajectorySnapshot_t {id, buffered, index, timeToEnd}`. `index` is
the points passed since the trajectory began: it only increases, and `clear()`
resets it to 0. All fields are 0 when the buffer is empty.

## Invariants

- Buffered points are strictly increasing in `t`.
- An append is accepted or rejected **as a whole**. It is rejected with the first
  failing reason, checked in this order:
  - any point has `t ≤ now` (`point in the past`);
  - points within the batch are not strictly increasing (`out of order`);
  - `id` differs from the buffered `id` while the buffer is not empty
    (`id mismatch`). An empty buffer takes the new `id`;
  - the buffer after the splice, anchor included, would exceed capacity
    (`buffer full`).

  A rejected append changes nothing except the past segments it dropped. An empty
  batch is accepted and changes nothing (the dispatcher rejects it as `INVALID`
  first).
- No limit check on angles at upload. The horizon is enforced at runtime by the
  supervisor's permit; elevation ends by limit switches (D25).
- Points whose segment is fully in the past are dropped, freeing capacity for the
  rolling window: while two or more points are buffered and the second one's
  `t ≤ now`, the front point is dropped. The last point is never dropped. Both
  `setpoint` and `append` drop first, so an append frees capacity even before a tick.
- **Horizon during a trajectory:** time keeps advancing and `setpoint(now)` keeps
  following the points whatever the permits are. While elevation is blocked at the
  horizon, azimuth continues. When the block clears, the shaper brings elevation back
  to the setpoint within the rate and acceleration caps.
- An append never changes the setpoint at `now`: points before the batch's first `t`
  are kept, and the anchor holds the current value. From there the path bends toward
  the new points; the shaper still applies its caps.
- The buffer never outlives a trajectory: it is cleared when the mode leaves
  Trajectory and on entering Fault or Updating, so a later `StartTrajectory` cannot
  resume stale points and a new `id` is always accepted afterwards. Appends are
  accepted in every mode, without a supervisor gate. Points uploaded outside
  Trajectory, including in Fault or Updating after the entry clear, are kept for a
  later `StartTrajectory`, unless an abort clears them.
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
- Interpolation fractions come from differences of the `uint64_t` times, so they
  stay exact over the whole range.
- No azimuth wrap handling: axis angles are multi-turn and the ground planner sends
  continuous angles ([05](../05-pointing-and-time.md)).
- Proposed: linear interpolation first. With points seconds apart, the tracking
  error from linear segments is far below the IMU pointing error. Cubic is the
  upgrade if testing shows a visible kink at segment boundaries.
- `timeToEnd = last.t − now`, reported so the ground station knows when to append.

## Testing

**Unit:** pure tests with scripted `now`, no fakes:

- every rejection reason and the check order, including a batch where only the last
  point is bad (whole batch rejected, buffer unchanged), and an empty batch;
- splice: a batch starting inside the buffer replaces the later points and keeps
  the earlier ones; a batch at an existing point's `t` replaces that point; a batch
  before the first point replaces everything;
- splice anchor: points `{100, 0°}`, `{110, 10°}`, `now = 104` (setpoint 4°); a batch
  `{110, 20°}` gives setpoint 4° at 104 (not 8°) and 20° at 110; a batch starting
  after the running segment adds no anchor; an append after the end anchors the held
  point; the anchor counts toward capacity;
- interpolation at, between, before, and after points; times beyond 2^53 µs; no
  azimuth wrap;
- rolling: several segments drop in one call, points at `now` stay, append drops
  before checking capacity, a rejected append still drops;
- `clear()` empties the buffer and resets `id` and points passed; a new `id` is
  accepted afterwards;
- end flag after the last point; single-point go-to.

**SIL only:** rolling upload from `ground-core` while tracking, and link drop with
buffer run-out ([06](../06-testing-and-simulation.md)).

**Bench only:** nothing.
