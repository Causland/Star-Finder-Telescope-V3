# Star Finder Telescope V3

A self-pointing telescope: ask for "moon", "jupiter", or a star and it finds and
tracks it. An ESP32 on a custom alt-azimuth mount drives the axes, focus, and camera;
a laptop ground station does the astronomy, planning, and UI, over the telescope's
own Wi-Fi access point. Fully offline in the field.

V3 is a rebuild of [V2](https://github.com/Causland/Star-Finder-Telescope-V2).

## Status

Architecture and contracts are written. The protocol schemas are defined. The firmware
core (axis control, safety supervisor, setpoint sources, trajectory executor, control
loop, command dispatcher, link, telemetry, IMU, config store, GPS) is implemented and
host-tested, and runs on hardware through bench apps and the firmware composition root.
Log forwarding is built: the telescope sends its log lines to the laptop, and the Log
page shows them and can save them to a file. The ground app's Config page edits the
telescope's config, saves it on the telescope, resets it, and backs it up to a file.
Focus is nudged from the keys `[` and `]` on every page, and from buttons on the Motion
page. OTA is built: the Firmware page streams an image to the telescope, which activates it and
confirms it after the reboot, or rolls back (tested against the simulator; the ESP32 side is not
tried on hardware yet). The camera is built: the Camera page shows live view, sets exposure and
gain, saves full-resolution photos to a folder, and focuses by the live view with **Autofocus**;
**Centre and sync** on the Pointing page centres the target by it
(tested against the simulator; the ESP32
driver is not tried on hardware yet). The ground station is a
`ground-core` session (link, time sync, telemetry, manual moves) tested against the
simulator, and an egui app on top of it (jogs, go-to, test tracks, telemetry and log
pages) that can start the simulator itself. It also does Orient, Sync, and go-to and
tracking for the Moon, the planets and 100 named stars. It redials a dropped link every
second and carries on: a track resumes, a stop asked for meanwhile is sent first, and the
orientation is kept unless the telescope rebooted. The hardware is not tried yet.

## Repository

| Path | Contents |
| --- | --- |
| [`telescope/`](telescope/) | ESP32 firmware (ESP-IDF, C++26) and its host build: unit tests, simulator |
| [`docs/architecture/`](docs/architecture/) | Architecture, decision log, diagrams |
| [`ground/`](ground/) | Ground station, Rust: `ground-core` session and generated protocol types, egui app `ground-ui` |
| [`proto/`](proto/) | Protobuf messages shared by telescope and ground station |
| [`hardware/`](hardware/) | Mount: 3D-printed parts, what to measure, how to build it |

Start with the [architecture overview](docs/architecture/README.md). Firmware setup and
build steps are in [`telescope/README.md`](telescope/README.md).
