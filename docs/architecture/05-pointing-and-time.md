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
axis points. If the firmware loses the turn count (feedback gap too long to unwrap),
it increments the axis's `epoch` in telemetry and the mount model re-calibrates that
axis. Resolving that for pointing is the mount model's job. Safety does not
rely on it: the firmware enforces elevation with limit switches (mechanical ends) and
the accelerometer (horizon), see 02.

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

**1-star sync (V3).** After the user centers a known object (centering by re-plan,
D26) and confirms it, the ground station stores the difference between the mount
model's axis angles for that object and the actual ones as a per-axis offset, and
applies it to every later plan (D33). It is dropped when the IMU orientation is
re-taken, the telescope reboots, or an axis reports a new `epoch` (lost turn count,
[axis](core/axis.md)).

**Acceptance target:** after startup orientation, a go-to puts the Moon in the
camera frame; after a 1-star sync, a go-to to a bright planet in the same session
lands in the frame. When the camera is chosen, its field of view is measured, along
with backlash, pointing repeatability, and tracking drift, to check the target is
reachable.

Practices that keep the magnetometer usable:

- **Read while quiet.** Use orientation readings only when no servo carries
  current: mode Hold, focus idle (no focus target, output stopped; Hold alone still
  allows focus moves), a settling time elapsed, and successive readings agree.
  Heading error is measured at several tube elevations when the hardware is built,
  since the elevation servo moves relative to the IMU.
- **Heading from the elevation axle.** Derive azimuth heading from the direction of
  the elevation axle (fixed in the IMU frame, horizontal on a level mount at any tube
  angle), not from where the tube points, which degenerates near the zenith.
- **Hard-iron calibration by spinning.** The servo magnets ride on the rotating
  assembly with the IMU, so a slow 360° azimuth spin lets the ground station fit and
  remove their constant offset. Unlimited azimuth (D16) makes this a routine step.

**Future replacements (not in V3):** two-star alignment; plate solving camera
frames against a star catalog for automatic alignment and drift correction.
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
- **Azimuth wrap.** Axis angles are continuous and multi-turn, so one sky azimuth
  matches many axis angles (360° of axis apart). The planner chooses: for go-to, the
  axis angle nearest the current position (shortest path); while tracking, each point
  continuous with the previous one, so a target crossing north never commands a
  near-full reverse turn.
- **Feasibility.** The planner checks rates and accelerations against the
  telescope's caps before upload; near the zenith alt-az tracking can exceed them
  (03).
- On link loss the telescope runs out its buffer and holds. The buffer horizon is
  therefore also the "keep tracking without the laptop" duration.
