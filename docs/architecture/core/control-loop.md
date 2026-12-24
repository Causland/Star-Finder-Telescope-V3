# Control Loop

Part of the [application core](00-overview.md).

## Responsibility

Runs one control tick: it calls the motion and safety components in a fixed order,
moves values between them, applies queued command intents, and publishes one
consistent set of snapshots. It is the only place that knows the order of a tick.

It does not decide anything itself (the [safety supervisor](safety-supervisor.md)
decides), and it does not schedule itself: whatever runs the tick (thread, loop,
coroutine) is outside it. On the ESP32 the control task runs it
([02](../02-telescope-firmware.md#execution-model), D14).

## Owned state

- The control components: [supervisor](safety-supervisor.md),
  [trajectory executor](trajectory-executor.md),
  [setpoint sources](setpoint-sources.md) (manual control, focus control, shapers),
  three [axes](axis.md), [IMU](imu.md).
- The **intent queue**: bounded queue of `Intent`s from the
  [command dispatcher](command-dispatcher.md), each with a reply slot.
- The latest published snapshot set.

## Contract

**Tick:** `tick(now)`. The caller reads `Clock` once and passes `now`; every
component in the tick sees the same `now`.

Order within a tick:

1. **Drain intents.** Single-owner intents are answered by their owner now:
   `TrajectoryAppend` → executor; `ApplyConfig` (from `ConfigSet` or `ConfigReset`,
   already validated by the [config store](config-store.md)) → `apply(section)` on the
   supervisor, the IMU, each axis, and each shaper, so the new config governs this whole
   tick. Mode requests and gated intents (`SaveConfig` → `CONFIG_SAVE`) are held for
   step 3.
2. **Read inputs.** Limit switches (`DigitalInput`), IMU sample → [IMU](imu.md) step,
   each [axis](axis.md) `measure` (`PulseCapture` → unwrap → angle, `feedbackOk`),
   and the latest snapshots of components outside the tick: `LinkState`
   ([link](link.md)), OTA session state ([OTA](ota.md)). Everything after this step
   sees this tick's measurements, so lost feedback stops the outputs in the same
   tick.
3. **Supervisor step.** `step(now, SupervisorInputs)` decides the held intents with
   this tick's inputs → mode, fault reason, permits, intent decisions, clear flags.
4. **Apply decisions.** For each accepted intent, call its second owner in a fixed
   order: manual control (`set`/`clear`), focus control (`set`), OTA (`start`). An
   accepted `SaveConfig` has no second owner in the tick: the dispatcher writes the
   config when the result reaches it, so the flash write stays out of the tick. The
   second owner's result is the response; a refusal by the supervisor is the response
   without calling it. Then apply the clear flags
   (executor `clear()`, focus `clear()`). Every result is stamped with this tick's
   `now` and goes back through its reply slot.
5. **Select setpoint source by mode:** Trajectory → executor `setpoint(now)`;
   Manual → manual control; Hold, Fault, Updating → none for az/el. Focus → focus
   control in Hold, Manual, Trajectory.
6. **Shape.** Each axis's target goes through its shaper with that axis's permit.
7. **Axis actuate.** Each [axis](axis.md) runs its controller on the angle measured
   in step 2 and applies its permit.
8. **Write outputs.** Each axis writes `PwmOutput` (pulse or `stop()`).
9. **Publish snapshots.** One consistent set: `SupervisorOutputs_t`, three
   `AxisSnapshot_t`s, `TrajectorySnapshot_t`, `ImuSnapshot_t`, manual and focus state,
   tick overruns. The config is not in the set: the [config store](config-store.md)
   lives on the network task and answers `ConfigGet` itself.

**Inputs:**

| Input | Source |
| --- | --- |
| `now` | scheduler (reads `Clock`) |
| `Intent`s | [command dispatcher](command-dispatcher.md), via the intent queue |
| `LinkState`, OTA session state | latest snapshots of [link](link.md) and [OTA](ota.md) |
| Overrun reports | scheduler (`noteOverrun()`) |
| Hardware | `DigitalInput`, `ImuSensor`, `PulseCapture` via components |

**Outputs:**

| Output | Consumer |
| --- | --- |
| `IntentResult` + `now` | command dispatcher (becomes the response) |
| Snapshot set | [telemetry](telemetry.md), command dispatcher (immediate-path reads), OTA (mode) |
| `PwmOutput` calls | hardware |

**Enqueue:** `submit(Intent) → accepted | busy`. Full queue → `busy`; the dispatcher
answers `rejected{busy}` at once.

**Results:** each `Intent_t` carries a `tag` chosen by the dispatcher. `tick` returns
one `IntentResult_t {tag, result, now}` per drained intent, in queue order, valid
until the next tick; this list is the reply slots.

### Implementation status

`core::ControlLoop` (`core/control/control_loop.hpp`) implements the tick for the
components built so far. Intents: `TrajectoryAppend`, `StartTrajectory`,
`AbortTrajectory`, `ManualMove` (rate or go-to), `StopManual`, `Focus`, `ClearFault`,
`ApplyConfig` (a whole validated `ControlLoopConfig_t`), `SaveConfig` (the save gate).
`BeginUpdate` (from `OtaBegin`; size and SHA-256). The link and OTA snapshots come in as
`TickInputs_t`, the per-tick inputs from outside the tick.

Details the steps above leave open:

- The `settled` flags that the supervisor, manual control, and focus control read are
  the previous tick's shaper outputs. Shaping runs later in the tick (step 6), so
  those are the latest values when they decide.
- Manual control is cleared whenever the mode after step 3 is not Manual. That covers
  every way of leaving Manual (stop, link loss, fault, ...) with one rule.
- A manual rate integrates from each axis's previous shaped position, or from this
  tick's measured angle while that shaper is idle.
- Steps 7 and 8 are one call: `Axis::actuate` runs the controller and writes the
  pulse or `stop()`.
- The control loop holds the intent queue (8 intents of up to 32 points each) and the
  trajectory buffer, about 15 KB (measured on the host). On the ESP32 it is a static object, not on a task
  stack.

### What it requires of the scheduler

- `tick(now)` is called at a fixed rate with bounded jitter.
- A tick never waits on I/O: every hardware call in it is non-blocking.
- Everything that crosses between the tick and the rest of the firmware is one of
  three hand-offs, and whichever execution model is chosen only has to make these
  safe (e.g. a lock-free queue and double-buffered snapshots):
  - **intents in:** `submit` into the intent queue, results back through reply slots;
  - **snapshots out:** the published set (step 9);
  - **snapshots in:** the latest snapshots of components outside the tick (link, OTA),
    read once in step 2.

  The OTA session's `start` is called from step 4, never from outside the tick, and
  the session's own state is published as a snapshot for step 2.

## Invariants

- Tick order is fixed; no component calls another during a tick.
- Mode-dependent intents are decided by the supervisor with the same tick's inputs;
  second owners are called only after the supervisor accepted.
- One `now` per tick.
- Every drained intent gets exactly one result.
- Snapshots are published only at the end of a tick, so readers never see a
  half-updated set.
- A tick has bounded work: at most the queue capacity of intents, and fixed work per
  component.

## Variation points

- **Execution model** (threads, round robin, coroutines, core split): changes only
  who calls `tick`, `submit`, and snapshot reads, and how the two hand-offs are made
  safe. The tick contract does not change.
- **Tick rate**: a config value (reboot to apply), within a compiled-in range.
- **More components in the tick** (e.g. a future calibration routine): a new step
  between existing steps, documented here.

## Methodology

- Composition by value: components are members, constructed by the composition root
  with references to their hardware interfaces.
- Queue capacity is a compile-time constant sized for one burst of commands from the
  ground station: 8 (`MAX_REQUESTS_PER_STEP`, the most requests the supervisor decides
  in one step).
- Proposed: the scheduler checks tick overrun (tick took longer than the period) and
  reports it with `noteOverrun()`; the control loop counts overruns in its snapshot
  for telemetry. Whether an overrun should be a fault is open until real timings are
  measured.

## Testing

**Unit:** the whole control loop runs in a unit test with every hardware fake and a
scripted `now`, so a full tick is deterministic (`host/test/control_loop_test.cpp`,
with an ideal plant: each axis's feedback reads its previous shaped position):

- tick order: an intent queued before tick N is visible in tick N's snapshots and
  its result carries tick N's `now`;
- feedback lost in tick N's sample → Fault and `stop()` in tick N, not N+1;
- two-owner sequencing: `ManualMove` refused by the supervisor never reaches manual
  control; `ClearFault` is decided with the same tick's inputs; accepted `OtaBegin`
  calls OTA `start` in the same tick and its result is the response (`OtaBeginReply` with the OTA port on accept);
- `ApplyConfig` reaches the components before the supervisor step of the same tick,
  and keeps the mode and position; `SaveConfig` is refused while an axis moves;
- a refused focus move in Fault leaves no target to move after `ClearFault`;
- a limit switch blocks its direction and appears in the axis snapshot;
- the horizon limit acts on the filtered IMU elevation, and an IMU that goes silent
  faults;
- clear flags: trajectory end and Fault clear the buffer; Fault clears the focus
  target;
- queue overflow returns `busy`;
- every mode produces the expected setpoint source and `PwmOutput` calls (e.g. Hold →
  `stop()` on az/el);
- end-to-end in-process scenarios: append points, start, run ticks through the
  buffer, end in Hold.

**SIL only:** real-time behavior (rate, jitter) of the host scheduler in
`telescope-sim`.

**Bench only:** nothing in this component. Timing on the ESP32 (jitter, overrun
under Wi-Fi load) is a property of the platform scheduler, measured on the bench.
