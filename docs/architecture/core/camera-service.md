# Camera Service

Part of the [application core](00-overview.md).

## Responsibility

Runs the camera in two ways ([04](../04-communication.md#channels)):

- **Live view:** small JPEG frames at a set rate, split into UDP datagrams, best
  effort. Frames may drop.
- **Capture:** one full-resolution still, streamed reliably over the capture TCP
  channel.

Also applies sensor settings. Runs outside the control tick, in bounded steps, so a
large frame never stalls anything else.

## Owned state

- State: `Idle`, `LiveView`, `Capturing`.
- Current camera settings, live-view rate, frame counter.
- Progress of the frame being read (bytes read of the frame size).
- `ConfigSection`: default settings, live-view resolution and rate, bytes per step.

## Contract

**Operations** (immediate path from the [command dispatcher](command-dispatcher.md)):

- `configure(settings) → IntentResult`: refused while `Capturing`.
- `live_view(on, rate) → IntentResult`.
- `capture() → IntentResult`: accepted from `Idle` or `LiveView`; the response
  carries the capture ID. After the capture, the service returns to the state it
  was in before.

**Step:** `step(now)`: advances the current state by at most a bounded number of
bytes.

**Pure part:** `chunk(frame_id, bytes) → datagrams` with `{frame_id, chunk_index,
chunk_count}` headers sized to fit one UDP datagram.

**Inputs:**

| Input | Source |
| --- | --- |
| Camera commands | dispatcher |
| Frame bytes | `CameraSensor` |
| Mode (stop live view in Updating) | [supervisor](safety-supervisor.md) snapshot |

**Outputs:**

| Output | Consumer |
| --- | --- |
| Live-view datagrams | [link](link.md) UDP sender |
| Capture stream | capture TCP channel (shell) |

**Snapshot:** state, frame counter, live-view frames dropped.

## Invariants

- One frame in progress at a time.
- A step reads and sends at most the configured number of bytes.
- A live-view frame that cannot be sent in time is dropped whole; a partial frame is
  never sent as complete.
- A capture is sent complete or reported failed; a sensor error or a dropped capture
  connection ends it as failed and returns to the previous state.
- Live view stops on entering Updating.

## Variation points

- **Sensor:** another camera changes the `CameraSensor` implementation; the service
  works on JPEG bytes.
- **Live-view transport:** chunked UDP today; MJPEG over TCP would change only the
  live-view shell.
- **Plate solving or autofocus later** run on the ground on captured frames; no change
  here.

## Methodology

- Live view: at each period, `start_capture(small)`, wait for `frame_size`, read in
  bounded pieces, chunk, send. If the next period comes while a frame is still in
  progress, that period is skipped (counted as dropped).
- Capture: `start_capture(full)`, then stream bytes over the capture connection with a
  length-prefixed header (capture ID, size). The ground station holds the capture
  connection open; the telescope does not dial out.

## Testing

**Unit:**

- `chunk`: sizes, headers, last-chunk length, a single-byte frame;
- state machine with the `CameraSensor` fake: each command in each state, capture
  from live view returns to live view, sensor failure mid-frame, step byte bound,
  skipped live-view periods counted.

**SIL only:** the capture TCP shell and live-view UDP with generated frames,
including "capture during live view → full image arrives intact"
([06](../06-testing-and-simulation.md)).

**Bench only:** nothing in this component. SPI/I2C transfer with the real ArduCAM is
a `platform_esp32` driver check.
