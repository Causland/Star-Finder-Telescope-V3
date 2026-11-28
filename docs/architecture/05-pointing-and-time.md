# 05 — Pointing and Time

## Coordinate chain

From "Moon" to servo PWM:

```text
target name
   │  Ephemeris (Skyfield)           ground
   ▼
sky az/el at UTC instants, for GPS location
   │  Mount model                    ground
   ▼
axis angles (az_axis, el_axis) at UTC instants
   │  Time sync (UTC → telescope clock)   ground
   ▼
trajectory points {t_telescope, az_axis, el_axis}
   │  upload (TCP)
   ▼
trajectory executor: interpolated setpoint per control tick   telescope
   │  axis PID
   ▼
servo PWM  →  gear train  →  axis  →  servo feedback (encoder)
```

The telescope only ever sees the last two representations. The sky never crosses the
wire.

![Track target sequence](diagrams/track-sequence.svg)

## Axis angles

Each Feedback 360 reports the servo shaft angle within one turn. Through the gear
train, one axis revolution is many servo turns, so the firmware counts turns and
reports a continuous **axis angle** (degrees, relative to power-on position).

The turn count at power-on is unknown, so axis angle alone does not say where the
axis points. Resolving that for pointing is the mount model's job. The one exception
is safety: the firmware anchors elevation from its accelerometer at boot so it can
enforce elevation limits on its own (see 02).

## Mount model

Maps axis angles ↔ sky az/el. Lives entirely on the ground station, behind one
boundary, and is expected to change.

**V3 baseline: rough IMU orientation.**

- Accelerometer → mount tilt, and the elevation axis's true angle (gravity
  direction relative to the tube).
- Magnetometer → heading of the azimuth axis zero, corrected by magnetic
  declination for the GPS location (Skyfield/WMM data or a bundled table).
- Combined with the axis angles at the moment of the reading, this gives an offset
  (and tilt) for each axis.

Expected accuracy is degrees, dominated by magnetometer error near motors and metal.
Good enough to put the Moon or a bright planet in or near the camera frame.

**Future replacements (not in V3):** one- or two-star manual alignment; plate solving
camera frames against a star catalog for automatic alignment and drift correction.
Either drops in behind the same boundary.

## Time

**Rule: the telescope never needs UTC.** It runs on its monotonic clock
(`esp_timer`, µs since boot). Telemetry timestamps and trajectory points are in that
clock.

**The ground station owns the mapping** `telescope_clock ↔ UTC`:

- Every command response carries the telescope clock at handling time. With the
  send and receive times on the laptop, the ground station estimates the offset
  NTP-style (midpoint of the round trip). On a direct Wi-Fi link this is good to a
  few milliseconds; repeated pings refine it and track drift.
- Planning happens in UTC (Skyfield), then each instant is converted to telescope
  clock before upload.
- A telescope reboot resets its clock. The ground station detects the jump (clock
  went backwards or `Hello` reports a new boot) and re-syncs before uploading.

**Where UTC comes from:** the laptop's system clock. If the laptop has been offline
for a long time it may be off by seconds; when the GPS has a fix, the ground station
compares GPS UTC (from telemetry) with laptop UTC, warns on a large difference, and
can use GPS UTC instead.

**Why this is precise enough:** sidereal motion is ~15 arcsec per second of time. A
100 ms error is ~1.5 arcsec, far below the error of IMU orientation and servo
gearing.

The GPS fix matters for **position** (observer lat/lon/alt for Skyfield). Its time is
a cross-check.

## Trajectories

- **Rough points, fine interpolation.** The ground station samples at a coarse step
  (seconds); the telescope interpolates per control tick. Interpolation method
  (linear vs. cubic) is an implementation decision.
- **Rolling.** For tracking, the ground station keeps a window of future points
  buffered on the telescope and appends as time advances. This bounds memory on the
  ESP32 and allows indefinite tracking.
- **Go-to** is a trajectory with a single target point; the telescope's slew-rate
  limits shape the motion.
- On link loss the telescope runs out its buffer and holds. The buffer horizon is
  therefore also the "keep tracking without the laptop" duration.
