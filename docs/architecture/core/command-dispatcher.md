# Command Dispatcher

Part of the [application core](00-overview.md).

## Responsibility

Takes each decoded request from the [link](link.md), validates its fields, and gets
it answered by the component that owns the state it touches. Produces exactly one
response per request, stamped with telescope clock time.

It validates **shape** (field ranges, sizes, required fields). It does not check
**state** (mode, buffer contents, config bounds): the owner decides, and the owner's
`IntentResult` is the response.

## Owned state

- The request in flight, if one is waiting for a control-loop result, and the tag that
  identifies its result.
- Nothing else: answers to immediate requests come from published snapshots.

## Contract

A translator: it holds no reference to the control loop and does no I/O. The one owner it
calls directly is [telemetry](telemetry.md), for `SetTelemetryRate`: both run on the network
side, so no hand-off is needed.

**Operations:**

- `handle(now, request) → response | intent`. An immediate request is answered at once.
  A queued request becomes an `Intent` with a fresh tag and is then *in flight*.
- `complete(result) → response | none`. Turns the control loop's `IntentResult` for the
  in-flight tag into its response. Any other tag (stale or foreign) gives none and
  changes nothing.
- `busy(now) → rejected{busy}`. The caller reports that `submit` found the intent queue
  full. The request is no longer in flight.

**Hand-off.** The caller (the link side) submits the intent to the control loop. If the
queue is full, it sends `busy(now)`. Otherwise it waits for the tick's result with that
tag and sends `complete(result)`. `complete` returns none for a foreign tag, so the
caller checks it before sending. If the connection drops after `submit`, the caller still
passes the result to `complete` and discards the response: the request stays in flight
until then, and the next connection's requests wait. The dispatcher's only contact with the loop is
a value going in and a value coming back, so it is agnostic to the execution model, which is
decided (D14): the control loop on one core, the network task on the other.

**Two paths:**

| Path | Requests | Answered by | `now` on the response |
| --- | --- | --- | --- |
| Immediate | `Hello`, `Ping`, `ConfigGet`, `SetTelemetryRate`, `CameraConfig`, `LiveView`, `Capture` | dispatcher from snapshots, or the owner directly ([telemetry](telemetry.md), [config store](config-store.md), [camera service](camera-service.md)) | dispatcher's `now` |
| Queued | `TrajectoryAppend`, `TrajectoryStart`, `TrajectoryAbort`, `ManualMove`, `Focus`, `ConfigSet`, `ConfigSave`, `ConfigReset`, `ClearFault`, `OtaBegin` | owner inside a control tick, via the intent queue | that tick's `now` |

Queued requests touch control-loop state, so they are applied between ticks, never
during one. A request whose owner this firmware does not have yet is answered at once
with `rejected{unsupported: <request name>}`. It is not validated and never queued.
That is the case for the camera requests where the platform passes no camera (the control
bench). A request type this firmware does not know (e.g. from a newer protocol) is
answered the same way, with an empty name. Owners of each command are listed in the
[overview](00-overview.md#command-owners).

**Inputs:**

| Input | Source |
| --- | --- |
| Requests | [link](link.md) framing |
| `IntentResult` | [control loop](control-loop.md) |
| Snapshots | control loop, config store, GPS, telemetry |
| `now` | the caller of `handle` |

**Outputs:**

| Output | Consumer |
| --- | --- |
| `Intent` | control loop, through the caller's `submit` |
| Response | link |

**Snapshot:** `requests` counts every request handled. `rejected` counts every
`Rejected` response the dispatcher returns: invalid, unsupported, busy, and owner
refusals passed through `complete`.

## Invariants

- Every request gets exactly one response; responses go out in request order.
- One request in flight: the next request is not read until the current one is
  answered. This keeps responses in order without request IDs and costs at most one
  tick of latency per queued request.
- Shape errors are rejected here with `rejected{invalid: <field>}` and never reach an
  owner.
- Only the in-flight tag's result becomes a response; a stale or foreign result is
  never sent.
- A full intent queue gives `rejected{busy}` at once; nothing is half-applied.
- State refusals pass through unchanged from the owner (e.g. `abort trajectory first`,
  `axes moving`).

## Variation points

- **New commands:** add a row to the path table and an owner; the dispatcher's
  structure does not change.
- **Pipelining.** If one-in-flight latency ever matters, add request IDs to the
  protocol and allow several pending requests. Not needed now.
- **Execution model.** The dispatcher can run on the network side of a core split;
  its only links to the control loop are the intents and results its caller carries,
  and snapshot reads.

## Methodology

- Requests are a protobuf `oneof`; dispatch is a `switch` on the case, each case a
  few lines: validate shape, then answer or build an intent.
- `ManualMove` with a stop variant becomes `StopManual`; otherwise `EnterManual`.
- Shape validation, first failure wins:
  - no command set → `command`;
  - `TrajectoryAppend`: no points → `points`; any non-finite angle → `points.az_deg`,
    then `points.el_deg`. Time order, points in the past, capacity, and id are the
    executor's checks (state);
  - `ManualMove`: no variant → `move`; non-finite go-to angle or rate → that field
    (`go_to.az_deg`, `rate.el_deg_s`, …). Rates and angles are not bounded here: the
    shaper caps rates and the supervisor's permits guard angles;
  - `Focus`: no variant → `move`; non-finite `go_to_deg` or `jog_deg` → that field;
  - `SetTelemetryRate`: telemetry checks the rate → `rate_hz`.
- Owner refusals map one-to-one to the wire reason of the same name, with no detail.
- Hello-first is connection state: the link tracks it and answers through `helloFirst(now)`, `rejected{hello_first}`.
- `OtaBegin` is queued for the supervisor's gate (Hold only). On acceptance, the
  control loop starts the [OTA](ota.md) session with the announced size and hash in
  the same tick; the session's result is the response.
- `ConfigGet` is answered at once from the [config store](config-store.md), which
  lives on the network task beside the dispatcher: the whole effective `Config`.
- `ConfigSet` without a `config` → `config_invalid: config`. Otherwise the config store
  merges it onto the current config and validates the whole result; a broken bound or
  rule → `config_invalid: <field path>` (e.g. `az.pid.kp`), at once. A valid result is
  staged and queued as `ApplyConfig`, because applying new sections to control
  components must happen between ticks. `ConfigReset` stages the defaults the same way.
  On completion an accepted apply is committed to the store (even if the connection has
  dropped: the tick applied it) and answered `config_set{reboot_required}`; a refusal
  or `busy` discards it.
- `ConfigSave` is queued as `SaveConfig` for the supervisor's `CONFIG_SAVE` gate (no
  axis moving). On an accepted result the dispatcher's `complete` writes the config
  through `SettingsStore`; a failed write → `save_failed`. The write blocks on flash,
  so it runs on the network task, never in the tick.

## Testing

**Unit:** no fake needed. Tests check the returned intents, then feed scripted results
to `complete`:

- every request type: right path, right intent, response carries the right `now`
  (immediate: the dispatcher's; queued: the deciding tick's);
- unsupported requests are refused by name;
- shape errors for each validated field, including NaN and ±infinity;
- every owner refusal maps to its wire reason;
- `busy` rejects the in-flight request; stale, repeated, and foreign tags give no
  response;
- config: `ConfigGet` returns every field; `ConfigSet` out of bounds names the field;
  an apply is committed only on an accepted result, discarded on a refusal or `busy`;
  `ConfigSave` writes only after the gate, and a failed write keeps "unsaved";
- counters, tags, and a long firmware version truncated to fit;
- a request is in flight only between `handle` and its `complete` or `busy`.

**SIL only:** command round trips over TCP from `ground-core`, including time sync
from response timestamps.

**Bench only:** nothing.
