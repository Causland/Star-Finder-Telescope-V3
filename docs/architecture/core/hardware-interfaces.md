# Hardware Interfaces

Part of the [application core](00-overview.md).

The application core reaches hardware only through the interfaces below. Each has one
implementation per platform (`components/platform_esp32`, `host/sim`) and one shared
fake in `host/test` for unit tests. Implementations contain drivers only, no
decisions: anything that judges a reading (plausibility, filtering, limits) belongs
in a core component, where it is unit-tested.

Signatures are sketches to show the shape of each contract, not final declarations.
Units: time in µs of telescope clock (`now`), angles in degrees, pulse widths in µs.

## Summary

| Interface | Used by | ESP32 implementation | `host/sim` implementation |
| --- | --- | --- | --- |
| `PwmOutput` | [Axis](axis.md) | LEDC channel | Mount physics input |
| `PulseCapture` | [Axis](axis.md) | MCPWM capture | Mount physics output (Feedback 360 duty) |
| `DigitalInput` | [Safety supervisor](safety-supervisor.md) (via control loop) | GPIO | Switch at a configured axis position |
| `ByteStream` | [GPS](gps.md) | UART | Scripted NMEA |
| `ImuSensor` | [IMU](imu.md) | I2C driver | Derived from true orientation + noise |
| `CameraSensor` | [Camera service](camera-service.md) | `spi_master` + `i2c_master` (OV2640 tables) | Generated JPEG frames |
| `Clock` | Scheduler, composition root (they pass `now` to the [control loop](control-loop.md)) | `esp_timer` | Linux monotonic clock |
| `SettingsStore` | [Config store](config-store.md) | NVS (one blob) | Plain file |
| `FirmwareUpdateTarget` | [OTA](ota.md) | `esp_ota_ops` | File in a temp directory |
| `LogSource` | [Log forwarder](log-forwarder.md) | ESP-IDF log hook (`esp_log_set_vprintf`) | Host logging hook |
| `SystemInfo` | [Telemetry](telemetry.md) | `esp_get_free_heap_size` | Fixed value |

## PwmOutput

Sets the servo pulse width. One instance per axis.

```cpp
struct PwmOutput {
  virtual void set_pulse_us(uint32_t width) = 0;  // latest value wins
  virtual void stop() = 0;                         // no pulses: servo unpowered
};
```

- **ESP32:** LEDC channel. **Sim:** feeds the simulated servo model.
- **Fake:** records every call with the call index, so a test asserts the exact
  output sequence (including `stop()`).

## PulseCapture

Latest duty-cycle measurement of the Feedback 360 signal. Hardware timestamps the
edges; the interface returns the most recent complete period.

```cpp
struct PulseSample { uint32_t high_us; uint32_t period_us; uint64_t at; };
struct PulseCapture {
  virtual std::optional<PulseSample> latest() = 0;  // nullopt: no edge captured yet
};
```

- `at` is the telescope clock time of the falling edge. Staleness is judged by the
  [axis](axis.md), not here.
- **ESP32:** MCPWM capture ISR stores the last period. **Sim:** derived from the
  simulated shaft angle.
- **Fake:** scripted sequence of samples, including `nullopt`, a stale `at`, and
  out-of-range duty values.

## DigitalInput

One limit switch.

```cpp
struct DigitalInput {
  virtual bool active() = 0;  // true: switch pressed (polarity handled by platform)
};
```

- Four instances: focus low/high, elevation low/high.
- **Fake:** settable value per call or scripted sequence (e.g. bouncing, stuck on).

## ByteStream

Non-blocking byte source for the GPS UART.

```cpp
struct ByteStream {
  virtual std::size_t read(std::span<std::byte> out) = 0;  // returns bytes copied, may be 0
};
```

- **Fake:** replays a recorded NMEA file in chunks of configurable size, so tests
  cover sentences split across reads.

## ImuSensor

One magnetometer + accelerometer sample in calibrated units.

```cpp
struct ImuSample { Vec3 mag_uT; Vec3 accel_g; uint64_t at; };
struct ImuSensor {
  virtual std::optional<ImuSample> read() = 0;  // nullopt: bus error / not ready
};
```

- **Fake:** scripted samples, including bus errors and accelerations far from 1 g.

## CameraSensor

Configure the sensor, trigger a capture, read the frame out in pieces. Reading is
chunked so the caller controls how much work happens per step.

```cpp
struct CameraSensor {
  virtual Status configure(const CameraSettings&) = 0;
  virtual Status start_capture(Resolution) = 0;
  virtual std::optional<std::size_t> frame_size() = 0;   // nullopt: capture not done
  virtual std::size_t read(std::span<std::byte> out) = 0; // next bytes of the frame
};
```

- **ESP32:** ArduCAM over `spi_master` (FIFO) and `i2c_master` (sensor registers).
- **Fake:** returns a fixed byte pattern of a chosen size; can fail configure or
  never finish a capture.

## Clock

Monotonic telescope time.

```cpp
struct Clock {
  virtual uint64_t now_us() = 0;
  virtual void sleep_until_us(uint64_t t) = 0;
};
```

- Only the scheduler and the composition root call it. Components receive `now` as
  an argument ([testability rules](00-overview.md#testability-rules)), so most tests
  never need this fake.
- **Fake:** manual clock: `now_us()` returns a value the test sets; `sleep_until_us`
  advances it.

## SettingsStore

Loads and saves the configuration as one opaque blob.

```cpp
struct SettingsStore {
  virtual std::optional<std::string> load() = 0;   // nullopt: nothing stored / read error
  virtual Status save(std::string_view blob) = 0;  // atomic: old or new, never partial
};
```

- **ESP32:** one NVS key. **Sim:** a file, which a scenario can pre-populate.
- **Fake:** in-memory string; can be set to fail `save` or return corrupt text.

## FirmwareUpdateTarget

Writes a new firmware image to the inactive OTA slot. Owns everything ESP-IDF-specific
about OTA, including hashing, so core needs no crypto library.

```cpp
struct FirmwareUpdateTarget {
  virtual Status begin(std::size_t image_size) = 0;
  virtual Status write(std::span<const std::byte> chunk) = 0;
  virtual std::expected<Sha256, Status> finish() = 0;  // validates image, returns its hash
  virtual Status activate() = 0;    // set boot partition; reboot is the caller's next step
  virtual void mark_valid() = 0;    // cancel rollback for the running image
  virtual bool pending_verify() = 0; // running image is new and not yet marked valid
};
```

- **ESP32:** `esp_ota_begin/write/end`, `esp_partition_get_sha256`,
  `esp_ota_set_boot_partition`, `esp_ota_mark_app_valid_cancel_rollback`.
- **Sim:** writes to a temp file and hashes it; `activate` records the request.
- **Fake:** records calls; can fail at any call; returns a chosen hash.

## LogSource

Delivers log lines produced by the platform logger.

```cpp
struct LogSource {
  virtual std::optional<LogLine> next() = 0;  // nullopt: nothing pending
};
```

- The platform hook copies each line into a small lock-free ring and returns
  immediately. It never blocks or allocates in the caller, because ESP-IDF logs from
  any task, including the control loop. If that ring is full, the hook counts a drop.
  The policy for queueing and dropping lines on the way to the network lives in the
  [log forwarder](log-forwarder.md).
- **Fake:** queue of lines the test pushes.

## SystemInfo

Platform health figures for telemetry.

```cpp
struct SystemInfo {
  virtual std::size_t free_heap() = 0;
};
```

- **Fake:** returns a set value.

## Not abstracted

- **BSD sockets.** lwIP on ESP32 and Linux expose the same API, so the
  [link](link.md) socket shell is identical on both targets and covered by SIL tests.
  Everything with decisions (framing, link monitoring) is pure and unit-tested.
- **Wi-Fi access point bring-up.** One-time platform setup in `main`, with no logic
  shared with the simulator (which uses `localhost`).
- **Reboot.** Called by the composition root after [OTA](ota.md) requests it.
