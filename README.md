# Star Finder Telescope V3

A self-pointing telescope: ask for "moon", "jupiter", or a star and it finds and
tracks it. An ESP32 on a custom alt-azimuth mount drives the axes, focus, and camera;
a laptop ground station does the astronomy, planning, and UI, over the telescope's
own Wi-Fi access point. Fully offline in the field.

V3 is a rebuild of [V2](https://github.com/Causland/Star-Finder-Telescope-V2).

## Status

Architecture and contracts are written; firmware is scaffolding (build, CI, style
tooling) with no telescope behavior yet. The ground station, protocol, and hardware
are planned.

## Repository

| Path | Contents |
| --- | --- |
| [`telescope/`](telescope/) | ESP32 firmware (ESP-IDF, C++26) and its host build: unit tests, simulator |
| [`docs/architecture/`](docs/architecture/) | Architecture, decision log, diagrams |
| `ground/` | Ground station, Rust + egui (planned) |
| `proto/` | Shared protobuf messages (planned) |
| `hardware/` | Mount CAD, wiring, BOM (planned) |

Start with the [architecture overview](docs/architecture/README.md). Firmware setup and
build steps are in [`telescope/README.md`](telescope/README.md).
