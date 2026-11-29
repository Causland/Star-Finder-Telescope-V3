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

- The request in flight, if one is waiting for a control-loop result.
- Nothing else: answers to immediate requests come from published snapshots.

## Contract

**Operation:** `handle(now, request) → response | pending`. A pending request
completes when the [control loop](control-loop.md) returns its `IntentResult`.

**Two paths:**

| Path | Requests | Answered by | `now` on the response |
| --- | --- | --- | --- |
| Immediate | `Hello`, `Ping`, `ConfigGet`, `SetTelemetryRate`, `CameraConfig`, `LiveView`, `Capture` | dispatcher from snapshots, or the owner directly ([telemetry](telemetry.md), [config store](config-store.md), [camera service](camera-service.md)) | dispatcher's `now` |
| Queued | `TrajectoryAppend`, `TrajectoryStart`, `TrajectoryAbort`, `ManualMove`, `Focus`, `ConfigSet`, `ConfigSave`, `ConfigReset`, `ClearFault`, `OtaBegin` | owner inside a control tick, via the intent queue | that tick's `now` |

Queued requests touch control-loop state, so they are applied between ticks, never
during one. Owners of each command are listed in the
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
| `Intent` | control loop (`submit`) |
| Response | link |

**Snapshot:** request and rejection counters.

## Invariants

- Every request gets exactly one response; responses go out in request order.
- One request in flight: the next request is not read until the current one is
  answered. This keeps responses in order without request IDs and costs at most one
  tick of latency per queued request.
- Shape errors are rejected here with `rejected{invalid: <field>}` and never reach an
  owner.
- A full intent queue gives `rejected{busy}` at once; nothing is half-applied.
- State refusals pass through unchanged from the owner (e.g. `abort trajectory first`,
  `axes moving`).

## Variation points

- **New commands:** add a row to the path table and an owner; the dispatcher's
  structure does not change.
- **Pipelining.** If one-in-flight latency ever matters, add request IDs to the
  protocol and allow several pending requests. Not needed now.
- **Execution model.** The dispatcher can run on the network side of a core split;
  its only links to the control loop are `submit` and snapshot reads.

## Methodology

- Requests are a protobuf `oneof`; dispatch is a `switch` on the case, each case a
  few lines: validate shape, then answer or build an intent.
- `ManualMove` with a stop variant becomes `StopManual`; otherwise `EnterManual`.
- `OtaBegin` is queued for the supervisor's gate (Hold only). On acceptance, the
  control loop starts the [OTA](ota.md) session with the announced size and hash in
  the same tick; the session's result is the response.
- `ConfigSet`/`ConfigReset` are queued, because applying new sections to control
  components must happen between ticks.

## Testing

**Unit:** with a fake intent sink (records intents, returns scripted results) and
fixed snapshots:

- every request type: right path, right intent, response carries the right `now`;
- shape errors for each validated field;
- `busy` when the sink is full;
- ordering: a queued request followed by `Ping` answers in request order.

**SIL only:** command round trips over TCP from `ground-core`, including time sync
from response timestamps.

**Bench only:** nothing.
