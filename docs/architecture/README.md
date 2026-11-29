# Star Finder Telescope V3 — Architecture

The Star Finder Telescope points itself at a requested sky object ("moon", "jupiter",
a star) and tracks it. V3 is a rebuild of V2 (`Star-Finder-Telescope-V2`), which
reached manual control, basic trajectories, camera capture, logs, and OTA, but never
established where the telescope actually points in the sky.

These documents describe the high-level architecture. They deliberately stop short of
implementation detail; each component's internals are decided when that component is
built.

## Documents

| Doc | Covers |
| --- | --- |
| [01-system-overview.md](01-system-overview.md) | The three parts, who owns what, end-to-end flow |
| [02-telescope-firmware.md](02-telescope-firmware.md) | ESP32 firmware: layers, modules, safety, execution model (open) |
| [core/00-overview.md](core/00-overview.md) | Firmware application core: component contracts, control tick, command dispatch, modes, testability |
| [03-ground-station.md](03-ground-station.md) | Rust desktop app: crates, modules, Skyfield via PyO3 |
| [04-communication.md](04-communication.md) | Wi-Fi link, channels, protobuf, message families |
| [05-pointing-and-time.md](05-pointing-and-time.md) | Coordinate chain, mount model, clocks and time sync |
| [06-testing-and-simulation.md](06-testing-and-simulation.md) | Unit tests, host simulator, end-to-end tests |
| [07-hardware.md](07-hardware.md) | Mount, sensors, actuators (detail deferred) |
| [decisions.md](decisions.md) | Decision log with the alternatives considered |

Diagrams live in [`diagrams/`](diagrams/) as editable draw.io sources (`.drawio`)
with SVG exports (`.svg`) that render in Markdown viewers. Diagrams that only concern
the application core design live in [`core/diagrams/`](core/diagrams/). Edit the
`.drawio`, then re-export:

```bash
drawio -x -f svg -o docs/architecture/diagrams/<name>.svg docs/architecture/diagrams/<name>.drawio
```

## Guiding principles

1. **Thin telescope, smart ground station.** The ESP32 does hardware I/O, closed-loop
   axis control, trajectory interpolation, and safety. Everything that needs astronomy,
   planning, or judgment runs on the laptop.
2. **The telescope enforces safety on its own.** Limit switches, soft limits, and
   link-loss behavior never depend on the ground station behaving.
3. **One source of truth for the wire format.** Messages are defined once in
   `proto/` and generated for both C++ and Rust.
4. **Testable without hardware.** Firmware logic depends on small hardware interfaces,
   so the same code runs against a simulated mount on Linux. End-to-end tests drive
   the real ground station logic against that simulator.
5. **Replaceable pointing model.** How encoder angles map to the sky (today: a rough
   IMU-based orientation refined by a 1-star sync) sits behind one boundary so it can
   be upgraded later (two-star alignment, plate solving) without touching anything
   else.

## Goals

- Point at and track named solar-system objects and catalog stars from a field
  location with no internet.
- Live camera view for aiming and focusing; full-resolution still capture.
- Manual control of both axes and focus.
- Over-the-air firmware updates and remote logs (carried over from V2).
- Runtime-tunable parameters (PID gains, calibration, limits) in persistent config
  on the telescope (NVS), downloadable and editable from the ground station. OTA is
  for software changes only.
- End-to-end testing against a simulator, in CI.

## Non-goals (for now)

- Arcsecond-class pointing accuracy. Rough IMU orientation is the V3 baseline.
- Autofocus. Designed for (positional focus commands, camera feedback on the ground)
  but not built.
- Plate solving / multi-star alignment. Slot reserved in the mount model.
- Phone or browser control. The ground station is a laptop-native app.
- Internet-dependent features (online ephemerides, cloud services).

## Repository layout

```
telescope/        ESP-IDF project (C++26) + host simulator build
ground/           Rust workspace (ground-core, ground-ui, ephemeris)
proto/            Shared protobuf message definitions
hardware/         Mount CAD, wiring, BOM (later)
docs/architecture This documentation
```
