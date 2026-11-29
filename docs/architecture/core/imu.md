# IMU

Part of the [application core](00-overview.md).

## Responsibility

Reads magnetometer and accelerometer samples, and computes the one piece of
orientation math on board: **tube elevation** relative to the horizon from the
gravity vector, filtered, with a plausibility flag. The
[safety supervisor](safety-supervisor.md) uses it for the horizon limit.

Raw magnetometer and accelerometer vectors pass through to telemetry for the ground
station's mount model ([05](../05-pointing-and-time.md#mount-model)). Heading,
declination, and tilt are computed on the ground, not here.

## Owned state

- Filtered tube elevation and the time of the last accepted sample.
- Latest raw sample.
- `ConfigSection`: sensor-to-tube mounting (which sensor axis points along the tube),
  1 g tolerance, filter time constant, stale timeout.

## Contract

**Step:** `step(now, sample | none) → ImuSnapshot_t`, called by the
[control loop](control-loop.md) (step 2) with the result of `ImuSensor::read()`.

**Inputs:**

| Input | Source |
| --- | --- |
| `ImuSample_t` or none | `ImuSensor` |
| `now` | control loop |

**Outputs:**

| Output | Consumer |
| --- | --- |
| `ImuSnapshot_t {mag, accel, tubeElevation, plausible}` | supervisor (`tubeElevation`, `plausible`), telemetry (raw vectors) |

## Invariants

- A sample is accepted only if `| |accel| − 1 g |` is within the tolerance. Rejected
  samples (handling, vibration) do not move the filter.
- `plausible == false` when the last accepted sample is older than the stale timeout
  (no samples, bus errors, or a run of rejected samples).
- How long implausibility is tolerated before a fault is the supervisor's decision,
  not the IMU's.
- No sample → state unchanged except plausibility aging. `step` never blocks.

## Variation points

- **Sensor.** Another IMU changes the `ImuSensor` implementation and the mounting
  config only.
- **Filter.** First-order low-pass today; a complementary filter with a gyro would
  replace the filter and add a sample field.
- **Orientation upgrades** stay on the ground station behind the mount model; this
  component only ever owns tube elevation for safety.

## Methodology

- Tube elevation = `atan2(a_tube, sqrt(a_x² + a_y²))` where `a_tube` is the
  acceleration component along the tube axis, from the mounting config.
- Filter: exponential low-pass with the configured time constant, using the time
  between accepted samples.
- Magnetometer readings are passed through raw. They are only meaningful with no
  servo current: Hold turns az/el outputs off (D28), but focus can still move in
  Hold. The ground station picks readings from telemetry by its quiet condition
  ([05](../05-pointing-and-time.md#mount-model)).

## Testing

**Unit:** pure tests with scripted samples and `now`:

- elevation from known gravity vectors (0°, 45°, 90°, below horizon) for the
  configured mounting;
- samples outside the 1 g tolerance are ignored;
- plausibility drops after the stale timeout and returns on the next good sample;
- filter step response with uneven sample spacing.

**SIL only:** horizon limit stop with the simulated IMU (noise, bias) from a ground
station trajectory below the horizon ([06](../06-testing-and-simulation.md)).

**Bench only:** nothing in this component. Sensor mounting and real vibration levels
are checked when the hardware is built.
