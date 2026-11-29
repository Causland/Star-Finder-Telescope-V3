# Log Forwarder

Part of the [application core](00-overview.md).

## Responsibility

Forwards firmware log lines to the ground station over the logs UDP channel
([04](../04-communication.md#channels)), a V2 feature. It takes lines from
`LogSource`, queues them, and sends them when a ground station is connected.

It never blocks whoever logged the line, including the control loop.

## Owned state

- Bounded queue of log lines.
- Drop counter (lines lost in the platform hook plus lines dropped from this queue).
- `ConfigSection`: minimum level to forward, lines sent per step.

## Contract

**Step:** `step(now)`: moves pending lines from `LogSource` into the queue, then sends
up to the configured number of lines to the [link](link.md). Runs outside the control
tick.

**Inputs:**

| Input | Source |
| --- | --- |
| Log lines | `LogSource` |
| Ground station connected | [link](link.md) snapshot |

**Outputs:**

| Output | Consumer |
| --- | --- |
| Log datagrams | link UDP sender |
| Drop count | [telemetry](telemetry.md) |

**Snapshot:** queue depth, drop count.

## Invariants

- When the queue is full, the **oldest** line is dropped and counted.
- With no ground station connected, lines stay queued (bounded), so boot logs are seen
  when the ground station connects.
- The forwarder does not log per line it sends. Otherwise every send would create a
  new line.
- Lines are sent in the order they were logged.

## Variation points

- **Destination:** UDP today; another sink (serial, a ring kept for crash reports)
  replaces the send step.
- **Filtering:** per-tag levels could be added to the section without changing the
  queue.

## Methodology

- Fixed-size ring of fixed-length lines (long lines are truncated and marked), no heap.
- Drop-oldest rather than drop-newest: the newest lines are usually the ones that
  explain a problem.

## Testing

**Unit:** with the `LogSource` fake: queue overflow drops oldest and counts, ordering,
no-client queueing, per-step send bound, truncation of long lines, level filter.

**SIL only:** log lines from `telescope-sim` arriving at `ground-core`.

**Bench only:** nothing in this component. The ESP-IDF log hook is a
`platform_esp32` driver.
