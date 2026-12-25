# Hardware Interfaces

Part of the [application core](00-overview.md).

The application core reaches hardware only through the interfaces below. Each has one
implementation per platform (`components/platform_esp32`, `host/sim`) and one shared
fake in `host/test` for unit tests. Implementations contain drivers only, no
decisions: anything that judges a reading (plausibility, filtering, limits) belongs
in a core component, where it is unit-tested.

Signatures are sketches to show the shape of each contract, not final declarations.
They omit what every interface declares per the
[style guide](../../cpp-style-guide.md#interfaces): `public:`, deleted copy and move, and a
protected destructor.
Units: time in µs of telescope clock (`now`), angles in degrees, pulse widths in µs.

## Summary

| Interface | Used by | ESP32 implementation | `host/sim` implementation |
| --- | --- | --- | --- |
| `PwmOutput` | [Axis](axis.md) | MCPWM generator | Mount physics input |
| `PulseCapture` | [Axis](axis.md) | MCPWM capture | Mount physics output (Feedback 360 duty) |
| `DigitalInput` | [Safety supervisor](safety-supervisor.md) (via control loop) | GPIO | Switch at a configured axis position |
| `ByteStream` | [GPS](gps.md) | UART | Scripted NMEA |
| `ImuSensor` | [IMU](imu.md) | Reader task over two I2C drivers | Derived from true orientation + noise |
| `CameraSensor` | [Camera service](camera-service.md) | `spi_master` + `i2c_master` (OV2640 tables) | Generated JPEG frames |
| `Clock` | Scheduler, composition root (they pass `now` to the [control loop](control-loop.md)) | `esp_timer` | Linux monotonic clock |
| `SettingsStore` | [Config store](config-store.md) | NVS (one blob) | Plain file |
| `FirmwareUpdateTarget` | [OTA](ota.md) | `esp_ota_ops` | File in a temp directory |
| `LogSource` | [Log forwarder](log-forwarder.md) | ESP-IDF log hook (`esp_log_set_vprintf`) | Host logging hook |

## PwmOutput

Sets the servo pulse width. One instance per axis.

```cpp
class PwmOutput {
  virtual void setPulseUs(uint32_t widthUs) = 0;  // latest value wins
  virtual void stop() = 0;                         // no pulses: servo unpowered
};
```

- **ESP32:** MCPWM generator; the new width latches at the next frame without
  blocking. **Sim:** feeds the simulated servo model.
- **Fake:** records every call with the call index, so a test asserts the exact
  output sequence (including `stop()`).

## PulseCapture

Latest duty-cycle measurement of the Feedback 360 signal. Hardware timestamps the
edges; the interface returns the most recent complete period.

```cpp
struct PulseSample_t { uint32_t highUs; uint32_t periodUs; uint64_t atUs; };
class PulseCapture {
  virtual std::optional<PulseSample_t> latest() = 0;  // nullopt: no full period captured yet
};
```

- `atUs` is the telescope clock time of the falling edge. Staleness is judged by the
  [axis](axis.md), not here.
- **ESP32:** MCPWM capture ISR stores the last period. **Sim:** derived from the
  simulated shaft angle.
- **Fake:** returns the sample the test last set. The axis reads once per tick, so
  the test sets one before each step: `nullopt`, a stale `atUs`, or out-of-range duty
  values.

## DigitalInput

One limit switch.

```cpp
class DigitalInput {
  virtual bool active() = 0;  // true: switch pressed (polarity handled by platform)
};
```

- Four instances: focus low/high, elevation low/high.
- **Fake:** returns the state the test last set. The control loop reads each switch
  once per tick, so toggling it before each step is a bouncing switch and leaving it
  set is a stuck one.

## ByteStream

Non-blocking byte source for the GPS UART.

```cpp
class ByteStream {
  virtual std::size_t read(std::span<std::byte> out) = 0;  // returns bytes copied, may be 0
};
```

- **ESP32:** the UART driver's receive buffer, filled by its interrupt; the pin is
  receive-only. Bytes lost (an overrun, a loose wire) are not reported: the parser's
  checksum catches them.
- **Fake:** serves text the test pushed, in chunks of configurable size, so tests
  cover sentences split across reads.

## ImuSensor

Latest accelerometer + magnetometer sample in calibrated units, in the
[tube frame](imu.md#owned-state).

```cpp
struct ImuSample_t { Vec3_t accelG; std::optional<Vec3_t> magUT; uint64_t atUs; };
class ImuSensor {
  virtual std::optional<ImuSample_t> read() = 0;  // nullopt: no sample yet
};
```

- `read()` never blocks: the control tick calls it. It returns the same sample until a
  newer one is read; staleness is judged by the [IMU](imu.md) from `atUs`, the time of
  the accelerometer reading.
- `magUT` is none when only the magnetometer failed.
- **ESP32:** `ImuReader`, a task that reads the MPU-6050 and QMC5883P at 50 Hz, applies
  their mounting, and keeps the latest sample.
- **Fake:** scripted samples, including bus errors and accelerations far from 1 g.

## CameraSensor

Configure the sensor, trigger a capture, poll until its size is known, read the frame out in
pieces. Reading is chunked so the caller controls how much work happens per step.

```cpp
class CameraSensor {
  virtual bool configure(const CameraSettings_t&) = 0;     // clamps manual values to limits()
  virtual CameraLimits_t limits() const = 0;               // manual exposure and gain range
  virtual bool startCapture(Resolution) = 0;               // VGA_640x480 or UXGA_1600x1200
  virtual std::optional<std::size_t> frameSize() = 0;      // nullopt: not done; 0: failed
  virtual std::size_t read(std::span<std::byte> out) = 0;  // next bytes; 0: end or failure
  virtual std::size_t fifoLimitBytes() const = 0;          // a frame this large does not fit
};
```

- Only the camera task calls it, never the control tick: calls may block for a bus transfer,
  but never for a frame.
- **ESP32:** `esp32::ArducamOv2640`, the ArduCAM's FIFO over `spi_master` and the OV2640's
  registers over `i2c_master` (0x30, on the IMU's bus). Exposure in µs is converted to the
  sensor's line periods for each resolution, so the same µs gives the same brightness in
  live view and in a photo.
- **Sim:** `sim::SimCamera`, a generated JPEG: a disk whose brightness follows exposure ×
  gain, and the frame counter in a corner.
- **Fake:** frame bytes of a chosen size; can fail configure, never finish a capture, or
  fail part way through a frame.

## Clock

Monotonic telescope time.

```cpp
class Clock {
  virtual uint64_t nowUs() = 0;
  virtual void sleepUntilUs(uint64_t tUs) = 0;
};
```

- Only the scheduler and the composition root call it. Components receive `now` as
  an argument ([testability rules](00-overview.md#testability-rules)), so most tests
  never need this fake.
- **Fake:** manual clock: `nowUs()` returns a value the test sets; `sleepUntilUs`
  advances it.

## SettingsStore

Loads and saves the configuration as one opaque blob.

```cpp
class SettingsStore {
  // Bytes read into `buffer`; none: nothing stored, too large, or read error.
  virtual std::optional<std::size_t> load(std::span<std::byte> buffer) = 0;
  // Atomic: old or new, never partial. Error: a platform code for the log.
  virtual std::expected<void, int> save(std::span<const std::byte> blob) = 0;
};
```

- **ESP32:** `esp32::NvsSettingsStore`, one NVS blob (namespace `telescope`, key
  `config`); logs each save's size and time. **Sim:** a file, which a scenario can
  pre-populate.
- **Fake:** `test::FakeSettingsStore`, in-memory bytes; can be set to fail `save` or
  hold garbage.

## FirmwareUpdateTarget

Writes a new firmware image to the inactive OTA slot. Owns everything ESP-IDF-specific
about OTA, including hashing, so core needs no crypto library.

```cpp
class FirmwareUpdateTarget {
  virtual Status begin(std::size_t imageSize) = 0;
  virtual Status write(std::span<const std::byte> chunk) = 0;
  virtual std::expected<Sha256, Status> finish() = 0;  // validates image, returns its hash
  virtual Status activate() = 0;    // set boot partition; reboot is the caller's next step
  virtual bool markValid() = 0;     // cancel rollback for the running image; false on failure
  virtual bool pendingVerify() = 0; // running image is new and not yet marked valid
};
```

- **ESP32:** `esp_ota_begin/write/end`, `esp_partition_get_sha256`,
  `esp_ota_set_boot_partition`, `esp_ota_mark_app_valid_cancel_rollback`. `begin`
  passes `OTA_WITH_SEQUENTIAL_WRITES` so it does not block the tick
  ([OTA](ota.md#methodology)); it checks `imageSize` against the slot size itself.
- **Sim:** writes to a temp file and hashes it; `activate` records the request.
- **Fake:** records calls; can fail at any call; returns a chosen hash.

## LogSource

Delivers log lines produced by the platform logger.

```cpp
class LogSource {
  virtual std::optional<LogLine> next() = 0;  // nullopt: nothing pending
};
```

- The platform hook copies each line into a small lock-free ring and returns
  immediately. It never blocks or allocates in the caller, because ESP-IDF logs from
  any task, including the control loop. If that ring is full, the hook counts a drop.
  The policy for queueing and dropping lines on the way to the network lives in the
  [log forwarder](log-forwarder.md).
- **Fake:** queue of lines the test pushes.

## Not abstracted

- **BSD sockets.** lwIP on ESP32 and Linux expose the same API, so the
  [link](link.md) socket shell is identical on both targets and covered by SIL tests.
  Everything with decisions (framing, link monitoring) is pure and unit-tested.
- **Wi-Fi access point bring-up.** One-time platform setup in `main`, with no logic
  shared with the simulator (which uses `localhost`).
- **Free heap.** One number for [telemetry](telemetry.md), which takes it as a value from
  the runtime (`esp_get_free_heap_size` on the ESP32).
- **Reboot.** Called by the composition root after [OTA](ota.md) requests it.
