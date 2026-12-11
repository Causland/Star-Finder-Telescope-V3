# Star Finder Telescope V3

A self-pointing telescope: ask for "moon", "jupiter", or a star and it finds and
tracks it. An ESP32 on a custom alt-azimuth mount drives the axes, focus, and camera;
a laptop ground station does the astronomy, planning, and UI, over the telescope's
own Wi-Fi access point. Fully offline in the field.

V3 is a rebuild of [V2](https://github.com/Causland/Star-Finder-Telescope-V2).

## Status

Architecture and contracts are written. The protocol schemas are defined. The firmware
core (axis control, safety supervisor, setpoint sources, trajectory executor, control
loop, command dispatcher, link, telemetry, IMU) is implemented and host-tested, and runs on
hardware through bench apps and the firmware composition root; telemetry has so far been
checked only on the host. GPS, config store, camera,
log forwarding, and OTA are not built yet. The ground station and hardware are planned.

## Repository

| Path | Contents |
| --- | --- |
| [`telescope/`](telescope/) | ESP32 firmware (ESP-IDF, C++26) and its host build: unit tests, simulator |
| [`docs/architecture/`](docs/architecture/) | Architecture, decision log, diagrams |
| `ground/` | Ground station, Rust + egui (planned) |
| [`proto/`](proto/) | Protobuf messages shared by telescope and ground station |
| `hardware/` | Mount CAD, wiring, BOM (planned) |

Start with the [architecture overview](docs/architecture/README.md). Firmware setup and
build steps are in [`telescope/README.md`](telescope/README.md).
