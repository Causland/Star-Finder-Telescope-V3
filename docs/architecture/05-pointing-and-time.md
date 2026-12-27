# 05 — Pointing and Time

## Coordinate chain

From "Moon" to servo PWM:

```text
target name
   │  Ephemeris (pure Rust, D37)     ground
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
  declination for the GPS location (the World Magnetic Model, compiled in).
- Combined with the axis angles at the moment of the reading, this gives an offset
  (and tilt) for each axis.

Expected accuracy is degrees, dominated by magnetometer error near motors and metal.
Good enough to put the Moon or a bright planet in or near the camera frame.

**1-star sync (V3).** After the user centers a known object (centering by re-plan,
D26) and confirms it, the ground station stores the difference between the mount
model's axis angles for that object and the actual ones as a per-axis offset, and
applies it to every later plan (D33). It is dropped when the IMU orientation is
re-taken, the telescope reboots (a dropped link alone does not), or an axis reports a new `epoch` (lost turn count,
[axis](core/axis.md)).

**Centring by the camera** (`ground-core::centre`, D41). Centre and sync does the centring from
the live view. It looks for the target where the go-to ended, then every 1.3° beside that out to
8° of azimuth axis, then above and below. Two moves of 0.2° show how the camera is turned,
whether it is mirrored and how wide its picture is. The target is then brought to within 0.05°
of the middle by the ground station's own measurement, and the sync offset is taken from the path
followed. The Moon's place is the centre of its whole disk at every phase. Against the simulator's
truth the tube ends within 0.1° of the target, with 0.3° of gear play and a picture of 0.8° too
(`centre_sim.rs`). The estimated picture width with the 20 mm eyepiece is 2.4°; the real one is
not measured.

**Stars as targets.** The ephemeris also holds a compiled-in catalog of the 100
brightest stars that have an IAU name, with positions at J2000.0. A star's apparent place
comes from proper motion, precession, nutation and aberration, agreeing with Skyfield to
within 1 arcminute over 2000–2100. Go, tracking and sync treat a star like a planet; a star that never leaves the reachable elevations is followed until Stop. The
Targets panel lists the stars at the reachable elevations, and nothing is listed
without a GPS fix.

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

**Signs (D38).** A positive azimuth axis angle turns the tube clockwise seen from
above, like sky azimuth (clockwise from true north); a positive elevation axis angle
raises the tube. These are the simulator's frames; real hardware is made to match with
each axis's `reversed` config.

**Built (pointing slice, simulator only).** `ground-core::pointing` and the Pointing page
of `ground-ui`:

- **Orient** (`orient`): refused without a GPS fix, unless the telescope is in Hold (or
  Manual with every output off), or while a track runs. It spins the azimuth axis
  360° + 30° at 10 °/s, recording the magnetometer on every telemetry sample, and fits
  the hard-iron bias to the circle the samples trace. It then stops, waits for Hold with
  the az, el and focus outputs off, waits 2 s, and averages 20 successive readings that
  agree within 0.01 g and 1.5 µT per component; a reading that disagrees, or outputs
  coming on, starts the wait again. Whole procedure: 180 s at most. Stop, a fault, a
  lost turn count or another client's move aborts it; every exit stops the mount, and
  the orientation before it is kept.
- **Model:** the base's heading, pitch and roll and the elevation axis offset, solved
  exactly (no small-angle terms) from the fit and the quiet reading. Declination comes
  from WMM2025 (degree 12, coefficients compiled in). The bias component along the
  azimuth axis cannot be seen from one spin and is taken as 0; with the simulator's
  bias and a 1.8° base tilt that leaves about 0.12° of heading error.
- **Sky path** (`SkyPath`): the target's apparent place → model → axis angles, plus the
  sync and the nudge. At the start the azimuth axis angle takes the turn nearest the
  current one (a slew of at most half a turn); after that it is unwrapped along the
  path, so it never reverses at north.
- **Checks before a go-to** (`check_plan`, `plan_end`): the target must be at a
  reachable elevation, from `horizon_limit_deg` (from `ConfigGet`) + 2° to 80°, and stay
  there at least 5 minutes, and need no axis rate or acceleration above `max_rate_dps` /
  `max_accel_dps2` over the next 10 minutes (1 s central differences, from 60 s on: the
  slew is the telescope's). A refusal is shown as is. The path ends when the target
  leaves the reachable elevations at either end. 80° keeps a target on a base tilted by
  up to 2° off the high limit switch, at 82° of the axis: a pressed switch blocks the
  elevation and the track would carry on, pointing at the wrong place. The caps are
  checked only over those first 10 minutes: a longer track that later exceeds one ends
  when the telescope rejects the points, and the rejection is logged.
- **Sync:** while following a target, the measured axis angles of the last second, once
  every sample is within the axes' hold band (`hold_band_deg`, read at Orient) plus 0.2°
  of its setpoint (0.6° in the geared scenario below), minus the model's at the window's
  middle. The running path is replaced by
  the synced one without stopping; the offset applies to every later go-to. It is
  refused until the last go-to or nudge has landed (below), as the axes also look settled
  while they wait beside the target. The side each axis's gears are on is kept with it.
- **Landing:** every go-to, and every nudge of a track that follows a target, first waits
  beside the path by the hold band + the gear play + 0.5° (0.9° without play), on the side the
  target comes from, then turns onto the path the way the target moves (`Landing`). The
  waiting time covers the slew at the axis caps, so a nudge takes about 6 s. A nudge lands
  only the axes it moves. Elevation goes straight to the path if waiting would take it below
  the horizon limit + 0.5° or above 80°.
- **Stale orientation:** a new session, a telescope reboot (time sync sees the clock go
  back, or advance less than the laptop's by more than 2 s across a reconnect) or an
  `epoch` change on either axis discards the orientation and the sync and
  stops a track that follows a target; Go and Sync stay disabled until Orient runs again.
  A dropped link that comes back to the same boot does **not** discard them: the mount
  did not move its axes' reference. Re-orienting clears the sync.

**Acceptance in the simulator.** `ground-core/tests/pointing_sim.rs` runs Orient, go-to,
sync and tracking against `telescope-sim` with a geared scenario: gear ratio 6:1 on az
and el in both the sim's mount and the firmware config (the ratio that the
mount is designed with), a 0.4° hold band, a base pitched 1.5° and rolled −1° with a
heading of 37°, the default hard-iron bias and noise, and the sim's declination set to
the WMM value for its place and date (the test checks the pipeline, not the model's
agreement with an arbitrary field), and no gear play. Measured on 2026-12-26:

| Check | Criterion | Measured |
| --- | --- | --- |
| Planned pointing after Orient | 2° | 0.06–0.14° |
| Planned pointing on a second target after a sync | 0.5° | 0.06–0.13° |
| Planned pointing on a named star after a sync | 0.5° | 0.05–0.12° |
| Truth while tracking 120 s | 0.5° + following band | ≤ 0.42° (band ≤ 0.37°) |

The star leg samples its track for 30 s.

"Planned pointing" is where the tube would point with the axes on their setpoints.
While tracking, the setpoint moves slowly, so the firmware's hold band applies: an axis
holds anywhere within 0.4° of it (`Axis::updateHold`). A nudge of a test sweep smaller than
the hold band therefore does nothing until nudges add up past the band. A nudge of a target
lands, so a small one takes effect too.

**Gear play without landings.** The servo's feedback shows its own shaft, so play in the gears is a pointing
error that the firmware cannot see. A sync keeps the play of the side the gears were on. The
error therefore depends on the side a target is approached from: coming from the same side as
at the sync, the play cancels; from the other side, all of it shows. Measured on the simulator
(`gear_play_study`; play on both axes, a sync, then a second target at 26–30° elevation from
both sides, 10 s each; the largest planned pointing error of each run):

| Total play | No load, other side | Unbalanced tube, other side | Same side |
| --- | --- | --- | --- |
| 0° | 0.06° | | 0.06° |
| 0.2° | 0.23°, 0.29°, 0.31°, 0.38° | | ≤ 0.13° |
| 0.3° | 0.29°, 0.30°, 0.48° | 0.20° | ≤ 0.11° |
| 0.4° | 0.44°, 0.54°, 0.56° | | ≤ 0.10° |
| 0.6° | 0.83° | 0.48°, 0.51°, 0.63° | ≤ 0.13° |
| 0.8° | 0.91° | | 0.17° |
| 0.9° | | 0.73°, 0.77°, 0.81° | ≤ 0.07° |
| 1.0° | 1.32° | | 0.32° |

**The largest play that stayed under 0.5° in every run is 0.3°** (three runs with no load, one with). An
unbalanced tube presses the elevation gears to one side, so that only the azimuth play is left;
0.6° then passed one run of three. The error is about play × √(1 + cos² elevation) with no load
and play × cos elevation with one, plus or minus the 0.1–0.2° that is there without play.
At elevations below those measured it is up to 6 % (no load) or 13 % (load) larger.

**Gear play with landings.** Tracking turns each axis the way its target moves, which keeps
the gears on that side, so that is the side every move ends on. A target that moves the same way
as the sync target needs nothing more. One that moves the other way, such as a setting star after
a sync on a rising one, has the gears on the other side: `SkyPath` then adds the gear play that
the user entered on the Pointing page (`with_gear_play`), also when a target passes its highest
point while it is followed. With no gear play entered, Go says which axis is affected.

Every move waits beside the path, also one that already travels the right way: a long slew was
seen to run about 5° past its setpoint and come back, which leaves the gears on the wrong side.

Measured with 0.4° of play on both axes, after a sync on the Moon, on the highest star for each
way the axes can turn (`same_side_approach_cancels_gear_play_of_four_tenths` and
`same_side_study`; the largest planned pointing error over 20 s):

| Play | Play entered | Target moves as at the sync | Target moves the other way in one or both axes |
| --- | --- | --- | --- |
| 0.4° | 0.4° | ≤ 0.07° (4 visits) | ≤ 0.13° (8 visits) |
| 0.6° | 0.6° | 0.03° (1 visit) | ≤ 0.06° (3 visits) |
| 0.4° | 0 | 0.04° (1 visit) | 0.31°, 0.31°, 0.33° |
| 0.3° | 0 | 0.12° (1 visit) | 0.12°, 0.13°, 0.23° |

These stars were at 42° to 77° elevation; azimuth play counts for more lower in the sky.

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
- Planning happens in UTC (the ephemeris), then each instant is converted to
  telescope clock before upload.
- A telescope reboot resets its clock. The ground station detects the jump (clock
  went backwards, or advanced less than the laptop's across a reconnect) and re-syncs
  before uploading. The laptop's advance is timed on its monotonic clock, so a laptop
  UTC step during the drop is not taken for a reboot.

**Where UTC comes from:** the laptop's system clock. If the laptop has been offline
for a long time it may be off by seconds; when the GPS has a fix, the ground station
compares GPS UTC (from telemetry, advanced by the fix's age) with laptop UTC and the
header warns when they differ by more than 2 s. It does not switch to GPS UTC.

**Why this is precise enough:** sidereal motion is ~15 arcsec per second of time. A
100 ms error is ~1.5 arcsec, far below the error of IMU orientation and servo
gearing.

The GPS fix matters for **position** (observer lat/lon/alt for the ephemeris). Its time
is a cross-check.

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
