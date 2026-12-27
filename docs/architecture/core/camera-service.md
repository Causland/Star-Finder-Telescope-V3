# Camera Service

Part of the [application core](00-overview.md). `core::CameraService`.

## Responsibility

Runs the camera in two ways ([04](../04-communication.md#channels)):

- **Live view:** 640 × 480 JPEG frames at a set rate, split into UDP datagrams, best
  effort. Frames may drop.
- **Capture:** one 1600 × 1200 photo, streamed reliably over the capture TCP channel.

Also applies exposure and gain. Runs outside the control tick, in bounded steps, so a
large frame never stalls anything else.

## Owned state

- State: `Idle`, `LiveView`, `Capturing`, and the state to return to after a photo.
- Settings last applied and settings waiting for the next step; live-view rate.
- The frame or photo in progress (bytes read, bytes read but not yet sent) and counters.

Nothing is persisted: after a boot the camera is idle on auto exposure, and the ground
station sends its settings again.

## Contract

**Operations** (`core::CameraControl`, immediate path from the
[command dispatcher](command-dispatcher.md)). None touches the sensor or a socket: each
records the request, and the next step carries it out.

- `configure(settings) → applied settings, limits`: manual exposure and gain are clamped
  to the sensor's limits. Refused `CAMERA_BUSY` while `Capturing`, `OUT_OF_RANGE` for a
  gain that is not a number.
- `liveView(on, rate)`: 1–10 frames per second, else `OUT_OF_RANGE`. While `Capturing` it
  sets the state to return to.
- `capture() → capture ID`: from `Idle` or `LiveView`; refused `CAMERA_BUSY` while
  `Capturing`. The reply also carries the capture channel's port.
- All three are refused `WRONG_MODE` in Updating.

**Step:** `step(now, updating, link)`: applies waiting settings, then advances live view or
the photo by at most `CAMERA_STEP_BYTES` (4096) frame bytes.

**Pure part:** `LiveViewChunker` turns a frame's bytes into `LiveViewChunk` datagrams
(`frame_id`, `chunk_index`, `chunk_count`, up to 1400 bytes of JPEG).

**Inputs:**

| Input | Source |
| --- | --- |
| Camera commands | dispatcher |
| Frame bytes | `CameraSensor` |
| Updating | [supervisor](safety-supervisor.md) mode |

**Outputs** (through `core::CameraLink`, implemented by `runtime::CaptureServer`):

| Output | Consumer |
| --- | --- |
| Live-view datagrams | UDP, to the command client's address |
| Capture stream | capture TCP channel |

**Snapshot:** state, frames sent, frames dropped, photos failed, applied settings; sent in
[telemetry](telemetry.md).

## Invariants

- One frame in progress at a time.
- A step reads at most the configured number of bytes and never waits for the sensor or
  the network.
- A live-view frame is never sent as complete when it is not: an abandoned frame's
  remaining chunks are not sent, and the ground station discards it.
- A photo is sent complete or counted failed; either way the service returns to the state
  it was in before.
- No state lasts for good on a sensor or a ground station that stopped answering: every
  wait has a limit (below).
- Live view stops on entering Updating, and does not resume by itself.

## Variation points

- **Sensor:** another camera changes the `CameraSensor` implementation; the service
  works on JPEG bytes.
- **Live-view transport:** chunked UDP today; MJPEG over TCP would change only the
  `CameraLink`.
- **Autofocus, and plate solving later,** run on the ground on captured frames; no change
  here.

## Methodology

- **Live view:** at each period, `startCapture(VGA)`, wait for `frameSize`, then read in
  bounded pieces and send each chunk once its bytes are read, so no frame is buffered. A
  period that comes while a frame is in progress is skipped and counted dropped. A frame
  whose size is not known within 2 s (`LIVE_VIEW_SIZE_TIMEOUT_US`) is dropped, and the
  next period starts a new one.
- **Capture:** open the capture port, wait for the ground station to connect,
  `startCapture(UXGA)`, then send the length-delimited `CaptureHeader` (capture ID, size)
  and the JPEG. The telescope does not dial out. The link takes what it can without
  waiting; the rest stays buffered (one chunk at most) and goes first at the next step.
  A client that connects while no photo is in progress is refused, so one too late for its
  photo is not taken for the next one's.
- **A photo fails** when nobody connects within 5 s, its size is not known within 5 s, the
  sensor fails, the frame does not fit the FIFO, the connection is lost, or the stream
  makes no progress for 5 s. The connection is then closed, which the ground station sees
  as a short photo.
- **Threads:** `runtime::CameraRunner` wraps the service in a lock. The camera task steps
  it; the network task's requests wait at most one bounded step, and reading the snapshot
  never waits for one.

## Testing

**Unit:** the chunker; the state machine with fakes of `CameraSensor` and `CameraLink`
(each command in each state, the byte bound, each way a frame or photo fails, partial
sends); the runner and the capture server on loopback sockets.

**End to end** (`ground/ground-core/tests/camera_sim.rs`): live view arrives and decodes, a
photo during live view arrives whole and live view resumes, exposure changes brightness, a
photo nobody fetches fails and the next works, requests are refused in Updating.

**Bench only:** the ArduCAM/OV2640 driver (`esp32::ArducamOv2640`). It has not run on
hardware yet.
