# Decision Log

Each entry: what was decided, the alternatives considered, and why. **Decided** means
agreed with the project owner. **Proposed** means an architect's call recorded for
review; change freely.

---

### D1. Ground station is a laptop-native app — Decided

- **Chosen:** native desktop application on the laptop at the telescope.
- **Considered:** Rust/other server with a browser UI (laptop or Raspberry Pi), which
  would allow phone/tablet control; phone-first app.
- **Why:** simplest deployment and stack; one process owns math, networking, and UI.

### D2. Ground station in Rust with egui — Decided

- **Chosen:** Rust + egui (eframe).
- **Considered:** Rust + Tauri (web frontend: two languages and an IPC layer, close to
  V2's Dash + Quart split); Python + Qt (reuse V2 Python, but gives up the "more
  explicit language" goal and packages poorly).
- **Why:** one language; immediate-mode UI suits live plots and camera frames; single
  binary.

### D3. Astronomy via Skyfield embedded with PyO3 — Decided

- **Chosen:** Skyfield called in-process through PyO3, behind a Rust `Ephemeris`
  boundary; NumPy arrays read zero-copy.
- **Considered:** Python sidecar process (adds a process lifecycle and a protocol);
  pure-Rust ephemeris (hand-roll or hand-pick crates); Astropy (much heavier, adds
  nothing needed here).
- **Why:** mature, accurate, offline-capable library; data volumes are tiny so
  in-process is simplest; the boundary keeps a pure-Rust path open.
- **Cost:** must bundle a Python runtime, `skyfield`, `numpy`, and data files.

### D4. Rough IMU orientation as the initial mount model — Decided

- **Chosen:** magnetometer + accelerometer give rough heading and tilt; the
  telescope reports raw readings, the ground station computes orientation.
- **Considered:** manual star alignment; plate solving with the camera.
- **Why:** simplest path to "object lands near the frame". Kept behind a replaceable
  mount-model boundary on the ground station; expected to change.

### D5. Protocol Buffers for all messages — Decided

- **Chosen:** `.proto` files in `proto/`; nanopb on ESP32, prost in Rust.
- **Considered:** V2-style packed C structs (hand-mirrored per language, drift risk);
  a custom schema + generator (tool to maintain).
- **Why:** single source of truth, backward-compatible evolution, no heap on ESP32.

### D6. Telescope runs on its own clock; ground station owns UTC mapping — Decided

- **Chosen:** trajectory and telemetry timestamps in telescope monotonic clock; the
  ground station estimates the offset from command round trips; laptop clock is the
  UTC source, GPS UTC a cross-check.
- **Considered:** absolute UTC timestamps disciplined from GPS (fails without a GPS
  fix).
- **Why:** works with or without GPS fix; timing error budget (ms) is far below
  pointing error budget.

### D7. Drop the Arduino layer — Decided

- **Chosen:** ESP-IDF drivers directly (LEDC, MCPWM capture, `spi_master`,
  `i2c_master`); keep ArduCAM's OV2640 register tables as data; keep the
  TinyGPSPlus-ESPIDF fork.
- **Considered:** keep `arduino-esp32` as a component for ESP32Servo and the ArduCAM
  library.
- **Why:** V2 used little of those libraries (servo was one PWM call; feedback was
  already hand-written); hardware capture improves encoder precision; removes header
  conflicts; every hardware touch point sits behind an interface the simulator can
  replace.

### D8. Software-in-the-loop simulation on the host — Decided

- **Chosen:** firmware core builds for Linux with a simulated hardware platform
  (`telescope-sim`); end-to-end tests drive headless `ground-core` against it.
- **Considered:** QEMU emulation of the ESP32 (peripherals not emulated, slower);
  hardware-in-the-loop only (no CI, needs bench rig).
- **Why:** fast, CI-friendly, exercises real firmware logic and the real protocol.
  Hardware smoke tests can be added later.

### D9. Wi-Fi access point on the telescope — Decided (carried from V2)

- **Why:** works in a field with no infrastructure.

### D10. Commands over TCP; telemetry, logs, live view over UDP; captures over TCP — Proposed

- **Why:** reliable, ordered commands with explicit responses (V2's UDP commands
  dropped silently); best-effort for streams where stale data is worthless; separate
  reliable channel so large captures don't block commands.

### D11. Trajectories in axis angles, rolling buffer — Proposed

- **Why:** keeps sky and mount model off the telescope; rolling buffer bounds ESP32
  memory and allows indefinite tracking; buffer horizon doubles as link-loss
  tolerance.

### D12. Telescope-enforced safety and operating modes — Proposed

- Modes Hold / Manual / Trajectory / Fault / Updating owned by a safety supervisor;
  limit switches, soft limits, slew caps, and link-loss policy enforced on board.
- Elevation limits need true tube elevation, which axis angles (relative to power-on)
  don't give. The firmware computes tube elevation from the accelerometer at boot —
  the only orientation math on the telescope — so safety never depends on the ground
  station's mount model.

### D13. Focus commands are positional — Decided (intent), Proposed (shape)

- Manual focus now; autofocus later on the ground station using camera sharpness.
  Positional focus commands mean autofocus needs no firmware change.

### D14. Firmware layering — Proposed; execution model — Open

- Portable `core` + hardware interfaces + per-platform implementations; composition
  root in `main`. Replaces V2's global task registry.
- Scheduling (single-thread round robin, C++ coroutines, or a few threads) is left
  open as future architecture work. Constraints are recorded in 02.
- Use both ESP32 cores: networking (and possibly camera transfer) on one, control
  loop and the rest on the other. Exact split is open.

### D15. Persistent JSON config on the telescope — Decided

- **Chosen:** tunable parameters (PID gains, calibration, gear ratios, limits, rates)
  defined once in a firmware parameter table (type, default, hard bounds,
  live/reboot); stored as a single JSON blob in ESP-IDF NVS behind a
  `SettingsStore` interface; `ConfigGet` returns JSON, `ConfigSet` merges, validates,
  applies live where possible, and saves; `ConfigReset` restores defaults.
  Compiled-in defaults if nothing valid is stored. Hard safety bounds stay compiled
  in; config can only tighten them.
- **Considered:**
  - compile-time constants (every tuning change needs an OTA update);
  - JSON file on LittleFS (extra component, ~20–30 KB code, its own partition; no
    other use for a filesystem, since camera captures stream from the ArduCAM FIFO);
  - NVS with one key per parameter (multi-key updates are not atomic across a power
    cut);
  - protobuf blob in NVS (compact, but not readable when debugging and differs from
    the wire JSON).
- **Why:** tune at runtime against live telemetry; OTA only for software changes. NVS
  is already required by Wi-Fi, so storage adds no dependency. The simulator
  implements `SettingsStore` with a file.

### D16. Unlimited azimuth rotation — Decided

- Electronics ride on the rotating assembly and the azimuth gear drives against the
  base, so no cable-wrap limit is needed.
