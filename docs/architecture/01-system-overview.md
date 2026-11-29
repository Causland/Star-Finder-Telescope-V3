# 01 — System Overview

![System context](diagrams/system-context.svg)

## The three parts

### Physical telescope

A telescope on a custom alt-azimuth mount:

- **Azimuth and elevation axes**: each driven by a Parallax Feedback 360 continuous
  servo through a gear train for precision. The servo's feedback signal gives the
  servo shaft angle; the firmware unwraps it to a multi-turn axis angle.
- **Focus**: a third Feedback 360 servo directly on the focus knob, travel bounded by
  two limit switches.
- **GPS** (BN-180): position for pointing math; UTC as a cross-check.
- **IMU** (magnetometer + accelerometer): rough initial orientation of the mount
  (heading and tilt). New in V3.
- **Camera** (ArduCAM, OV2640) on the eyepiece/viewport.
- **ESP32** with Wi-Fi running the telescope firmware.

See [07-hardware.md](07-hardware.md).

### Telescope firmware (ESP32, C++26)

Owns hardware. Reads sensors, drives servos, runs a closed-loop controller per axis,
interpolates the uploaded trajectory, enforces safety, streams telemetry and camera
data, accepts commands. It knows nothing about the sky: it works in **axis angles**
and its **own monotonic clock**.

See [02-telescope-firmware.md](02-telescope-firmware.md).

### Ground station (laptop, Rust + egui)

Owns intelligence. Turns "track the Moon" into a trajectory of axis angles stamped in
telescope time, uploads it, and keeps it topped up. Computes sky positions with
Skyfield (embedded via PyO3), maintains the mount model that maps axis angles to sky
az/el, keeps the clock mapping between laptop UTC and telescope time, and presents
telemetry, camera view, and controls.

See [03-ground-station.md](03-ground-station.md).

## Responsibility split

| Concern | Telescope | Ground station |
| --- | --- | --- |
| Servo PWM, encoder decode, limit switches | Owns | — |
| Per-axis closed-loop control (PID) | Owns | Tunes gains via command |
| Trajectory interpolation between points | Owns | — |
| Trajectory generation (target → axis angles over time) | — | Owns |
| Sky positions (ephemeris, catalogs) | — | Owns (Skyfield) |
| Mount model (axis angles ↔ sky az/el) | Reports raw IMU + encoders | Owns |
| Time: UTC ↔ telescope clock | Reports its clock | Owns the mapping |
| Safety (limits, link loss) | Owns, unconditionally | Respects, displays |
| Camera sensor control and transfer | Owns | Displays, saves, (later) autofocus |
| Focus position | Executes positional/jog commands | Decides target (manual now, auto later) |
| Firmware updates | Receives image, verifies, swaps, rolls back if unhealthy | Streams image |

## End-to-end flow: "track the Moon"

1. Telescope powers on, joins nothing: it starts its own Wi-Fi access point.
2. Laptop joins the access point; ground station connects, syncs clocks, starts
   receiving telemetry (GPS fix, IMU, axis angles).
3. Mount model forms a rough orientation from IMU + current axis angles.
4. User picks "Moon". Planner asks Ephemeris for Moon az/el over the next minutes at
   the GPS location, converts each az/el through the mount model into axis angles,
   and stamps each point in telescope clock via time sync.
5. Ground station uploads the points; the telescope slews to the first point and
   follows the rest, interpolating between them.
6. Ground station appends new points ahead of execution for as long as tracking
   continues (rolling trajectory).
7. If the link drops, the telescope finishes what it has, then holds position.

See the sequence diagram in [05-pointing-and-time.md](05-pointing-and-time.md).
