# OTA

Part of the [application core](00-overview.md).

## Responsibility

Receives a firmware image streamed by the ground station, checks it against the size
and SHA-256 announced in `OtaBegin`, and activates it (D22). After the reboot, it
confirms the new image once a ground station connects, which cancels the
bootloader's rollback.

All ESP-IDF-specific work (writing the slot, hashing, setting the boot partition,
rollback) sits behind `FirmwareUpdateTarget`. The session logic here is pure and
unit-tested.

## Owned state

- Session state: `Idle`, `Receiving`, `Verifying`, `Activating`, `Failed`.
- Announced size and hash; bytes received; time of the last data.
- `confirmed`: the running image is marked valid.
- `lastFailure` (`OtaFailure`): why the last update failed; kept until the next accepted
  update.
- No `ConfigSection`: the data inactivity timeout is the constant
  `OTA_INACTIVITY_TIMEOUT_US` (5 s), not a tunable.

## Contract

The session is driven from two threads, so its methods split by caller. Only the OTA task
calls the target.

**Tick side** (never call the target):

- `start(now, size, sha256) → RequestResult`: called by the [control loop](control-loop.md)
  in tick step 4, after the [supervisor](safety-supervisor.md) accepted `BeginUpdate`
  (Hold → Updating). Accepts when the session is `Idle` with no deferred cleanup pending
  and `0 < size ≤ slot size`; otherwise `OTA_FAILED`. It does not open the slot. Its
  result is the `OtaBegin` response; an accept carries `OtaBeginReply` with the OTA port.
- `step(now, LinkState) → bool`: checks the inactivity timeout and that the link is
  `Connected`. Returns true on the one tick that reports a failure, and the session then
  returns to `Idle`.

**OTA task side** (call the target):

- `connected(now)`: the ground station opened the OTA connection; calls `begin()`. A
  failure ends the session in `Failed(BEGIN)`; a second connection after `begin()` ends it
  in `Failed(LINK)`.
- `data(now, bytes)`: calls `write`. At `bytes received == size`: `finish()` → compare
  hash → `activate()` → request reboot from the composition root.
- `service()`: the cleanup the tick deferred: `abort()` of a failed slot, and `markValid()`
  of a good boot.
- `accepting()`, `rebootRequested()`.

`snapshot()` is readable from any thread.

**Inputs:**

| Input | Source |
| --- | --- |
| `OtaBegin` accepted | [control loop](control-loop.md), after the supervisor gate |
| OTA connection, image bytes | OTA TCP channel shell |
| `LinkState` | [link](link.md) |

**Outputs:**

| Output | Consumer |
| --- | --- |
| `FirmwareUpdateTarget` calls | platform |
| `failed` (in the OTA snapshot) | supervisor (Updating → Hold), read in tick step 2 |
| Reboot request | composition root |

**Snapshot:** state, bytes received, `confirmed`, `bootedPendingVerify`, `lastFailure`.
Telemetry carries `ota_confirmed`, `booted_pending_verify` (the running image was pending
verification at boot, i.e. it is a new update rather than a rollback; it stays true after
confirmation) and `last_ota_failure` (`OtaFailure`: none, begin, too_long, write, finish,
hash, timeout, link), so the ground station learns why an update failed after the session
is back in `Idle`.

## Invariants

- **Fail closed.** Any of these ends the session in `Failed` and nothing is
  activated:
  - `start` refused (session not `Idle`, bad size) or `begin` failed;
  - more bytes than announced;
  - a `write` or `finish` error;
  - a hash mismatch;
  - no data for longer than `OTA_INACTIVITY_TIMEOUT_US`, counted from the accept and then
    from each `data`;
  - the link not `Connected` (silent or disconnected), as the supervisor judges it.

  Failed → the supervisor leaves Updating for Hold, and the session returns to `Idle`
  once the failure is reported.
- `activate()` is called only after `finish()` succeeded and the hash matches.
- Only one session at a time; `start` outside `Idle` is rejected.
- The tick never calls a flash operation and never waits behind one. A failed slot is
  aborted by `service` on the OTA task, not by the tick.
- **Confirmation:** at boot, if `pendingVerify()` is true, `confirmed` is false.
  The first time `LinkState` becomes `Connected`, `markValid()` is called and
  `confirmed` becomes true if it succeeded; a failed `markValid()` is retried the next
  time the link becomes `Connected`, not on every pass. If the image never gets that far,
  the next reboot rolls back to the previous image.
- Flash writes happen only in Updating, where all outputs are off.

## Variation points

- **Health criterion** for confirmation: "a ground station connected" today. A
  stricter one (e.g. a passing self-test) changes only the trigger in `step`.
- **Signed images:** a signature check can be added after `finish()` without changing
  the transport (D22).

## Methodology

- **Runtime wrapper.** `runtime::OtaService` serializes the two sides with one mutex. The
  OTA task holds it for whole calls, flash operations included, so the tick only tries
  it. `tick` skips `step` when the lock is held (the next uncontended tick runs it).
  `start` under contention is refused with `OTA_FAILED`, and the next tick reports that
  failure once, so the supervisor leaves Updating; so is any `start` the session refuses
  (e.g. one still `Failed` after a contended tick already reported that failure). A
  failure the OTA task causes is reported once too, even by a contended tick. `snapshot`
  reads a copy kept under its own small lock, so telemetry never waits behind flash
  either.
- **OTA channel shell.** `runtime::OtaServer` listens on TCP port 8004 (`OTA_PORT`; 0
  picks a free port, which `OtaBeginReply` reports). It accepts one client while the
  session is `accepting`, calls `connected` on that accept, and passes bytes to `data`;
  any other connection is closed at once. When the client hangs up the session times
  out; a new connection before then fails the update with `link` rather than reopening
  the slot, since the bytes already written cannot be resumed. It runs `service` after
  each pass. Sockets are non-blocking and close-on-exec.
- **`begin()` runs at connect, on the OTA task,** not in `start`: opening the slot is a
  flash operation, which the tick must not do. The cost is that the slot is opened only
  when the ground station connects; until then the session is `Receiving` with nothing
  open.
- The platform computes the hash, so core needs no crypto library. The ESP32 target
  hashes exactly the bytes written: `esp_partition_get_sha256` over a data-typed view of
  the slot sized to the bytes written, because on an app slot it returns the image's
  appended hash instead of a hash of the content.
- `begin()` must return quickly: the platform calls `esp_ota_begin` with
  `OTA_WITH_SEQUENTIAL_WRITES`, which erases flash sector by sector as `write` reaches
  it. Passing the image size instead erases that much up front and can block for seconds.
- **Ground side.** `ground_core::ota::update` checks Hold, sends `OtaBegin`, connects to the
  telescope's address on the port in `OtaBeginReply`, streams the image, and waits.
  Success is a reboot that reconnects confirmed, with `booted_pending_verify` set and the
  image's version running. The ground reports `RolledBack` when the reboot comes back
  confirmed but not `booted_pending_verify` (the old, already valid image booted; with
  bench builds the versions can match) or running another version, and
  `Telescope(reason)` when telemetry in Hold shows a `last_ota_failure` newer than the
  accept.

## Testing

**Unit:** session logic with the `FirmwareUpdateTarget` fake:

- happy path calls `begin`, `write`…, `finish`, `activate` in order and requests a
  reboot;
- each failure in the invariant list → `Failed`, no `activate`;
- `start` while not `Idle`, or `begin` failing → rejected and `failed` raised;
- confirmation: pending image + link connects → `markValid` once; not pending →
  confirmed at boot.

**Runtime:** `OtaService` and `OtaServer` against a fake target and real loopback sockets:
lock contention (refused `start`, skipped `step`, failure reported once), one client at a
time, hang-up and timeout.

**SIL:** built. `ground-core` streams an image to `telescope-sim` (file-backed target,
`sim::FileFirmwareTarget`) and the update completes through the simulator's re-exec
reboot; a hash mismatch (then a successful retry) and a cut stream end in Hold with the
reason in `last_ota_failure`; `OtaBegin` in a trajectory and an oversize image are
refused. `RolledBack` is covered by `ground-core`'s unit tests.

**Bench only:** nothing in this component. `EspFirmwareTarget` and bootloader rollback on
the real ESP32 are platform checks, run once on hardware; the firmware build in CI
compiles the target, but nothing runs it yet.
