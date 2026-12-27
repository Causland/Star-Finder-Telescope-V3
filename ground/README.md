# Ground station

The laptop side of Star Finder: a Cargo workspace in Rust. See
[03 — Ground Station](../docs/architecture/03-ground-station.md) for the design and the
[Rust style guide](../docs/rust-style-guide.md) for the conventions.

| Crate | Contents |
| --- | --- |
| [`proto/`](proto/) | `starfinder-proto`: Rust types generated from [`../proto`](../proto) at build time |
| [`ephemeris/`](ephemeris/) | Apparent az/el of the Moon, the bright planets (Meeus series) and the named stars, pure Rust, within 1′ of Skyfield over 2000–2100 |
| [`ground-core/`](ground-core/) | The session with the telescope: command link, idle pings, time sync, telemetry; `Session::track` follows a path with a rolling trajectory; `pointing`: Orient, the IMU mount model, sky paths, plan checks and the sync; `camera`, `focus`, `ota` (firmware updates), and the config field table and files |
| [`ground-ui/`](ground-ui/) | `ground-ui`: the egui app (Overview, Pointing, Motion, Camera, Telemetry, Config, Firmware, Log) over a controller that owns the session |

## Prerequisites

- [rustup](https://rustup.rs). [`rust-toolchain.toml`](rust-toolchain.toml) pins Rust 1.100
  with rustfmt and clippy; run `rustup toolchain install` here, or let the first `cargo`
  command install it.
- No `protoc`: the protocol is compiled in pure Rust by `protox`.
- For the end-to-end tests, the host simulator built from [`../telescope`](../telescope):

  ```sh
  cd telescope && cmake -S host -B build/host -G Ninja && cmake --build build/host --target telescope-sim
  ```

## Running the app

```sh
cargo run -p ground-ui
```

The header takes the telescope's address and the telemetry port; **Start simulator** starts
`telescope-sim` on free ports and connects to it (the address fields are left as they were),
so the app can be tried without hardware.
The simulator is found at `TELESCOPE_SIM`, else `telescope/build/host/sim/telescope-sim`;
build it with the command above. Space stops motion from any page unless a text field has
focus; Esc stops it always. Arrow keys jog on the Motion page. A held jog also stops by
itself if the UI sends no heartbeat for 250 ms.

`[` and `]` nudge focus in and out by the step chosen in the Motion page's Focus section
(Shift: a coarse step). They work on every page unless a text field has focus, and a held
key nudges once.

**Autofocus** on the Camera page finds the sharpest focus from the live view, in up to a minute.
Follow the target first: it must stay in the picture. Cancel leaves focus where it is.

To point at a target: on the Pointing page, **Orient** (a full azimuth turn and a quiet IMU
reading, about a minute; needs a GPS fix), then **Go** on a target (the Moon, a planet, or a named star from the filterable Stars list).
Centre it with the Motion page's nudges, then **Sync on** it: later targets start from the
corrected model. **Centre and sync** does both from the live view, in half a minute, or a few
minutes if it has to search; focus first.
Each Go and nudge first stops about 1° beside the target, then moves onto it, so that the gears
always rest on the same side; Sync is greyed until then. Enter the measured **Gear play** of each
axis on the Pointing page, or sync again when a target moves the other way than the synced one.
A telescope reboot or a lost axis turn count discards the orientation; Orient again.

The Config page lists every telescope parameter, grouped. Typing a value stages it (the row
is highlighted); **Apply** sends all staged edits together, **Save** stores the running
config on the telescope so it survives a reboot, and fields tagged `reboot` take effect
only after one. **Export…** writes the telescope's current values to a `.toml` file and
**Import…** stages what a file changes, to be applied like any edit. The files are in
`starfinder/config` beside the logs folder: `$XDG_DATA_HOME/starfinder/config`, else
`~/.local/share/starfinder/config` (`~/Library/Application Support` on macOS, `%APPDATA%`
on Windows).

## Checks

Run from `ground/`; CI runs the same three:

```sh
cargo fmt --check
cargo clippy --all-targets -- -D warnings
cargo test
```

`cargo test` includes the end-to-end tests, which start `telescope-sim` for each test:
`sim.rs`, `camera_sim.rs`, `autofocus_sim.rs`, `centre_sim.rs`, `ota_sim.rs`, `tracker_sim.rs` and `pointing_sim.rs` in
`ground-core/tests/`, and `ground-ui/tests/controller_sim.rs`. To test `ground-core` alone, turn
on its test helpers: `cargo test -p ground-core --features test-support`.
`pointing_sim.rs` runs a geared scenario (gear ratio 6:1
on az and el, the ratio the mount is designed with; a 0.4° hold band; a tilted
base) and checks Orient, go-to, sync and tracking against the simulator's truth; it takes
a few minutes. One test puts 0.2° of play in the gears and comes to a target from both sides.
For other amounts, `gear_play_study` prints the pointing error per side as `STUDY` lines:
`GEAR_PLAY_DEG=0.4 GEAR_LOAD=none cargo test -p ground-core --features test-support --test pointing_sim gear_play_study -- --ignored --nocapture`
(`GEAR_LOAD=low` is a tube that is not balanced). `same_side_study` does the same for moves that
land from the side the target moves to, with `SAME_SIDE` as the gear play entered, as `SIDES`
lines. The simulator is found at
`telescope/build/host/sim/telescope-sim`, or at the path in `TELESCOPE_SIM`. Without it
those tests fail with the build command; they never skip.

## Talking to the real telescope

`SessionConfig::default()` connects to the telescope's access point at
`192.168.4.1:8000` and receives telemetry on UDP port 8001, the port the telescope
sends to. Only one program on the laptop can hold that port: with another ground station
or `telescope/tools/link_client.py` running, `Session::connect` fails with an I/O error
for the bind. Log lines arrive on UDP port 8002, the same way: only one program can hold
it. If 8002 is busy, `Session::connect` still succeeds and the commands work; the
session runs without log lines, `SessionState::log_bind_error` says why, and the app
logs one warning ("telescope logs off: …").
