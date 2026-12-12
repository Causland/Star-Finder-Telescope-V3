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
- `ConfigSection` (`core::ImuConfig_t`): 1 g tolerance (0.1 g), filter time constant
  (100 ms), stale timeout (200 ms).

Samples arrive in the **tube frame**: x along the tube toward its sky end, y along the
elevation axis, z completing the frame. The `ImuSensor` implementation maps each chip's
axes to it, from one axis string per sensor in the build config
(`CONFIG_TELESCOPE_IMU_ACCEL_AXES`, `CONFIG_TELESCOPE_IMU_MAG_AXES`).

## Contract

**Step:** `step(now, sample | none) → ImuSnapshot_t`, called by the
[control loop](control-loop.md) (step 2) with the result of `ImuSensor::read()`.

**Apply:** `apply(ImuConfig_t)`, called by the control loop (step 1) for a new config.
Takes effect on the next step; the filtered elevation and sample history stay.

**Inputs:**

| Input | Source |
| --- | --- |
| `ImuSample_t` or none | `ImuSensor` |
| `now` | control loop |

**Outputs:**

| Output | Consumer |
| --- | --- |
| `ImuSnapshot_t {accelG, magUT, tubeElevationDeg, plausible}` | supervisor (`tubeElevationDeg`, `plausible`), telemetry (raw vectors) |

## Invariants

- A sample is accepted only if `| |accel| − 1 g |` is within the tolerance. Rejected
  samples (handling, vibration) do not move the filter.
- `plausible == false` when the last accepted sample is older than the stale timeout
  (no samples, bus errors, or a run of rejected samples).
- How long implausibility is tolerated before a fault is the supervisor's decision,
  not the IMU's.
- No sample → state unchanged except plausibility aging. `step` never blocks.
- A sample already seen (its `atUs` is not newer than the last one's) is ignored, so a
  tick faster than the sensor filters each sample once.
- The magnetometer is optional in each sample: when only it fails, tube elevation and the
  horizon limit carry on.

## Variation points

- **Sensor.** Another IMU changes the `ImuSensor` implementation and the mounting
  strings only.
- **Filter.** First-order low-pass today; a complementary filter with a gyro would
  replace the filter and add a sample field.
- **Orientation upgrades** stay on the ground station behind the mount model; this
  component only ever owns tube elevation for safety.

## Methodology

- Tube elevation = `atan2(a_x, sqrt(a_y² + a_z²))` in the tube frame, where the
  accelerometer at rest reads +1 g pointing up.
- Filter: exponential low-pass with the configured time constant, using the time
  between accepted samples. The first accepted sample sets the elevation directly.
- Magnetometer readings are passed through raw. They are only meaningful with no
  servo current: Hold turns az/el outputs off (D28), but focus can still move in
  Hold. The ground station picks readings from telemetry by its quiet condition
  ([05](../05-pointing-and-time.md#mount-model)).

## Testing

**Unit:** pure tests with scripted samples and `now`:

- elevation from known gravity vectors (0°, 45°, 90°, below horizon);
- parsing the mounting strings and mapping chip axes to the tube frame;
- a repeated sample is filtered once;
- samples outside the 1 g tolerance are ignored;
- plausibility drops after the stale timeout and returns on the next good sample;
- filter step response with uneven sample spacing.

**SIL only:** horizon limit stop with the simulated IMU (noise, bias) from a ground
station trajectory below the horizon ([06](../06-testing-and-simulation.md)).

**Bench only:** the sensors' mounting strings, and real tilt, shaking, and unplugging
([control bench](../../../telescope/bench/control/README.md), check 13).
