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
- `ConfigSection`: data inactivity timeout.

## Contract

**Operations:**

- `start(now, size, sha256) → IntentResult`: called by the
  [control loop](control-loop.md) in tick step 4, after the
  [supervisor](safety-supervisor.md) accepted `BeginUpdate` (Hold → Updating);
  calls `begin(size)`. Its result is the `OtaBegin` response.
- `data(now, bytes)`: from the OTA TCP channel shell; calls `write`.
- `step(now, LinkState)`: checks the inactivity timeout and runs confirmation.
- At `bytes received == size`: `finish()` → compare hash → `activate()` → request
  reboot from the composition root.

**Inputs:**

| Input | Source |
| --- | --- |
| `OtaBegin` accepted | [control loop](control-loop.md), after the supervisor gate |
| Image bytes | OTA TCP channel shell |
| `LinkState` | [link](link.md) |

**Outputs:**

| Output | Consumer |
| --- | --- |
| `FirmwareUpdateTarget` calls | platform |
| `failed` (in the OTA snapshot) | supervisor (Updating → Hold), read in tick step 2 |
| Reboot request | composition root |

**Snapshot:** state, bytes received, `confirmed`.

## Invariants

- **Fail closed.** Any of these ends the session in `Failed` and nothing is
  activated:
  - `start` refused (session not `Idle`) or `begin` failed;
  - more bytes than announced;
  - a `write` or `finish` error;
  - a hash mismatch;
  - no data for longer than the inactivity timeout;
  - link loss.

  Failed → the supervisor leaves Updating for Hold, and the session returns to `Idle`
  once the failure is reported.
- `activate()` is called only after `finish()` succeeded and the hash matches.
- Only one session at a time; `start` outside `Idle` is rejected.
- **Confirmation:** at boot, if `pendingVerify()` is true, `confirmed` is false.
  The first time `LinkState` becomes `Connected`, `markValid()` is called and
  `confirmed` becomes true. If the image never gets that far, the next reboot rolls
  back to the previous image.
- Flash writes happen only in Updating, where all outputs are off.

## Variation points

- **Health criterion** for confirmation: "a ground station connected" today. A
  stricter one (e.g. a passing self-test) changes only the trigger in `step`.
- **Signed images:** a signature check can be added after `finish()` without changing
  the transport (D22).

## Methodology

- The OTA channel shell accepts one connection while `Receiving` and passes bytes to
  `data`; it holds no other logic.
- The hash is computed by the platform (`esp_partition_get_sha256` after
  `esp_ota_end`), so core needs no crypto library.
- `begin(size)` must return quickly, because `start` runs inside the tick: the
  platform calls `esp_ota_begin` with `OTA_WITH_SEQUENTIAL_WRITES`, which erases
  flash sector by sector as `write` reaches it. Passing the image size instead
  erases that much up front and can block for seconds.

## Testing

**Unit:** session logic with the `FirmwareUpdateTarget` fake:

- happy path calls `begin`, `write`…, `finish`, `activate` in order and requests a
  reboot;
- each failure in the invariant list → `Failed`, no `activate`;
- `start` while not `Idle`, or `begin` failing → rejected and `failed` raised;
- confirmation: pending image + link connects → `markValid` once; not pending →
  confirmed at boot.

**SIL only:** stream an image from `ground-core` to `telescope-sim` (file-backed
target); interrupted stream ends in Hold.

**Bench only:** nothing in this component. Bootloader rollback on the real ESP32 is a
platform check, run once when OTA is first built.
