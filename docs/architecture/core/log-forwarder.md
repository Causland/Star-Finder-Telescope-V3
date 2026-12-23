# Log Forwarder

Part of the [application core](00-overview.md).

## Responsibility

Forwards firmware log lines to the ground station over the logs UDP channel
([04](../04-communication.md#channels), port 8002). It takes lines from `LogSource` and
from the [event logger](#event-logger), queues them, and sends them while a ground
station is connected. **Fire and forget:** with no command client the lines are
discarded; nothing is stored on the telescope.

It never blocks whoever logged the line, including the control loop.

## Owned state

- Bounded queue of 64 log lines (compiled in).
- Drop counter, reported as `log_lines_dropped` in [telemetry](telemetry.md). It counts only
  lines lost while the link is up (connected or silent): this queue overflowing, the
  platform capture ring overflowing, and the event rings overflowing. Lines discarded or
  overflowing while disconnected are not counted.
- `ConfigSection` `log_forwarder`: `min_level` (default Info) and `lines_per_step`
  (1–64, default 16), both read at boot.

## Contract

**Step:** `step(link, sink)`: moves pending lines from `LogSource` into the queue, then,
with the link `CONNECTED` or `SILENT`, sends up to `lines_per_step` of them to the sink
(`runtime::LogPublisher`, one `LogLine` datagram each to the command client's address).
With the link `DISCONNECTED` it discards the queue without counting. Runs on the network
task, outside the control tick, after telemetry.

**Inputs:**

| Input | Source |
| --- | --- |
| Log lines | `LogSource`, and `push` from the event logger |
| Link state | [link](link.md) snapshot |

**Outputs:**

| Output | Consumer |
| --- | --- |
| Log datagrams | `LogPublisher` (UDP sender) |
| Drop count | [telemetry](telemetry.md) |

**Snapshot:** queue depth, drop count.

## Event logger

Detects state changes and turns them into lines `L (ms) event: text`, `L` one of
`E W I D V`, `ms` the telescope clock. The control tick runs only compares and records
compact events in a lock-free ring (`TickEventDetector`); the network task detects link,
GPS events and the boot-config event (`NetworkEventDetector`), then formats every record and
`push`es it. Limit-switch and IMU events are limited to one per second per source.

| Level | Events |
| --- | --- |
| `E` | fault raised |
| `W` | limit hit, IMU implausible, GPS fix lost, config on defaults, link silent, overruns increasing |
| `I` | mode change, fault cleared, limit released, IMU plausible, GPS fix regained, config from storage, link connected |

There is no "disconnected" line: it could never arrive. The boot-config line (config from
storage, or on defaults and why) is remembered at boot and queued right after every
"link connected" line, so each client sees it; at boot itself no client can receive it.

## Invariants

- When the queue is full, the **oldest** line is dropped; it is counted only if the link
  is up.
- With no ground station connected, lines are discarded at the next step, boot lines
  included, and are not counted as dropped. Losing logs while disconnected is accepted.
- The forwarder does not log per line it sends. Otherwise every send would create a
  new line.
- Lines are sent in the order they were queued. Text is at most 199 bytes; longer text
  is cut and sent with `truncated = true`.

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
discard without a client, per-step send bound, truncation of long lines, level filter;
event formatting, rate limits and the tick's lock-free ring; `LogPublisher` over real
sockets (follows the current client, `truncated` survives).

**SIL only:** log lines from `telescope-sim --log-port` arriving at `ground-core`.

**Bench only:** nothing in this component. The ESP-IDF log hook (`esp32::EspLogSource`) is a
`platform_esp32` driver. It formats each `esp_log` line onto the caller's stack and pushes it
into `core::LogCapture` (a lock-free multi-producer ring of 64 lines; a full ring drops the
new line and counts it), then calls the previous `vprintf` so the serial console is unchanged.
Parsing (level letter, ANSI colour codes) and the ring are host-tested in
`esp_log_line_test.cpp`; the hook itself is compile-checked by CI only.
