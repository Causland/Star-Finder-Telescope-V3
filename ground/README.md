# Ground station

The laptop side of Star Finder: a Cargo workspace in Rust. See
[03 — Ground Station](../docs/architecture/03-ground-station.md) for the design.

| Crate | Contents |
| --- | --- |
| [`proto/`](proto/) | `starfinder-proto`: Rust types generated from [`../proto`](../proto) at build time |
| [`ground-core/`](ground-core/) | The session with the telescope: command link, idle pings, time sync, telemetry; `Session::track` follows a path with a rolling trajectory |

## Prerequisites

- [rustup](https://rustup.rs). [`rust-toolchain.toml`](rust-toolchain.toml) pins Rust 1.100
  with rustfmt and clippy; run `rustup toolchain install` here, or let the first `cargo`
  command install it.
- No `protoc`: the protocol is compiled in pure Rust by `protox`.
- For the end-to-end tests, the host simulator built from [`../telescope`](../telescope):

  ```sh
  cd telescope && cmake -S host -B build/host -G Ninja && cmake --build build/host --target telescope-sim
  ```

## Checks

Run from `ground/`; CI runs the same three:

```sh
cargo fmt --check
cargo clippy --all-targets -- -D warnings
cargo test
```

`cargo test` includes `ground-core/tests/sim.rs` and `ground-core/tests/tracker_sim.rs`,
which start `telescope-sim` for each test. The simulator is found at
`telescope/build/host/sim/telescope-sim`, or at the path in `TELESCOPE_SIM`. Without it
those tests fail with the build command; they never skip.

## Talking to the real telescope

`SessionConfig::default()` connects to the telescope's access point at
`192.168.4.1:8000` and receives telemetry on UDP port 8001, the port the telescope
sends to. Only one program on the laptop can hold that port: with another ground station
or `telescope/tools/link_client.py` running, `Session::connect` fails with an I/O error
for the bind.
