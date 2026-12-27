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
- **Amended by D37:** V3 uses a pure-Rust ephemeris; Skyfield is deferred.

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

- **Chosen:** ESP-IDF drivers directly (MCPWM for servo output and feedback capture,
  `spi_master`, `i2c_master`); keep ArduCAM's OV2640 register tables as data; a small
  RMC/GGA parser in the core instead of the TinyGPSPlus-ESPIDF fork, which wraps the
  Arduino library and reads its own clock, so fix age could not be unit-tested.
- **Considered:** keep `arduino-esp32` as a component for ESP32Servo and the ArduCAM
  library.
- **Why:** V2 used little of those libraries (servo was one PWM call; feedback was
  already hand-written); hardware capture improves encoder precision; removes header
  conflicts; every hardware touch point sits behind an interface the simulator can
  replace.
- **Servo output on MCPWM, not LEDC:** on the original ESP32, an LEDC duty write
  blocks until the previous write has latched at a 50 Hz frame boundary (about 40 ms
  per write on the bench), which held the control loop to 25 Hz instead of 100 Hz. An
  MCPWM compare value is buffered and latched at the next frame without waiting.

### D8. Software-in-the-loop simulation on the host — Decided

- **Chosen:** firmware core builds for Linux with a simulated hardware platform
  (`telescope-sim`); end-to-end tests drive headless `ground-core` against it.
- **Considered:** QEMU emulation of the ESP32 (peripherals not emulated, slower);
  hardware-in-the-loop only (no CI, needs bench rig).
- **Why:** fast, CI-friendly, exercises real firmware logic and the real protocol.
  Hardware smoke tests can be added later.

### D9. Wi-Fi access point on the telescope — Decided (carried from V2)

- **Why:** works in a field with no infrastructure.

### D10. Commands over TCP; telemetry, logs, live view over UDP; captures and OTA over TCP — Proposed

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
- Elevation limits cannot come from axis angles (relative to power-on). See D21 for
  how they are enforced; safety never depends on the ground station's mount model.
- Refined by the application core design: any fault stops the whole telescope (D24);
  Hold turns az/el outputs off (D28). Contracts in `core/safety-supervisor.md`.

### D13. Focus commands are positional — Decided (intent), Proposed (shape)

- Manual focus, and autofocus on the ground station using camera sharpness (D40).
  Positional focus commands mean autofocus needs no firmware change.

### D14. Firmware layering — Proposed; execution model — Decided

- Portable `core` + hardware interfaces + per-platform implementations; composition
  root in `main`. Replaces V2's global task registry.
- **Execution model, chosen:** one loop per core. Core 0 runs the network task (the
  network loop, beside Wi-Fi and TCP/IP); core 1 runs the control task (the fixed-rate
  control tick). Intents cross to core 1 in one queue, results of network
  requests cross back in another, the link state is an atomic the control task reads
  each tick, and each tick's snapshot is copied to the network task under a spinlock for
  telemetry. Details and constraints in 02.
- **Considered:** a single thread running a round-robin schedule of non-blocking steps;
  the same with C++ coroutines; a small set of threads per module (V2's approach). Two
  cores need at least one FreeRTOS task each anyway, so "single thread" became one loop
  per core with a defined handoff.
- The loops are portable (`runtime`); tasks, queues, and pinning live in `platform_esp32`,
  so the simulator runs the same loops without them.

### D15. Persistent protobuf config on the telescope — Decided

- **Chosen:** tunable parameters (PID gains, calibration, gear ratios, limits, rates)
  defined once in a firmware parameter table (hard bounds, live/reboot) over a
  protobuf `Config` message (`proto/config.proto`), which is both the wire format of
  `ConfigGet`/`ConfigSet` and the blob stored in ESP-IDF NVS behind a `SettingsStore`
  interface (one key). `ConfigGet` returns the whole `Config`; `ConfigSet` takes a
  partial one (field presence says what changes), merges, validates, and applies live
  where possible (saving is separate, see D20); `ConfigReset` restores defaults.
  Compiled-in defaults, from the composition root, if nothing valid is stored. Hard
  safety bounds stay compiled in; config can only tighten them.
- **Considered:**
  - compile-time constants (every tuning change needs an OTA update);
  - JSON blob in NVS (the first choice): readable, but cJSON allocates on every parse
    (breaks the no-heap rule) and left ESP-IDF 6 for the component registry, and the
    document (~2.5 KB) is several times the protobuf's size; a non-allocating tokenizer
    still leaves the serializer to write;
  - flat `key=value` text (tiny parser, but an invented format the ground station must
    also implement, as large as JSON);
  - JSON file on LittleFS (extra component, ~20–30 KB code, its own partition; no
    other use for a filesystem, since camera captures stream from the ArduCAM FIFO);
  - NVS with one key per parameter (multi-key updates are not atomic across a power
    cut).
- **Why:** tune at runtime against live telemetry; OTA only for software changes.
  Protobuf is already in both toolchains (nanopb, prost), has a fixed size known at
  build time and no heap, and handles version skew: a stored blob from another build
  loads, unknown fields skipped and missing ones defaulted. The costs: the stored blob
  is not readable text, and a parameter appears in three places (proto field, section
  struct, table row). NVS is already required by Wi-Fi, so storage adds no dependency.
  The simulator implements `SettingsStore` with a file.

### D16. Unlimited azimuth rotation — Decided

- Electronics ride on the rotating assembly and the azimuth gear drives against the
  base, so no cable-wrap limit is needed.

### D17. Firmware project layout — Decided

- **Chosen:** `telescope/` is an ESP-IDF project (`main/`, `components/core`,
  `components/platform_esp32`, `components/proto`) plus a separate plain-CMake host
  project in `telescope/host/` (`test/`, later `sim/`). `core` has one dual-mode `CMakeLists.txt`
  (ESP-IDF component under `idf.py`, plain library under the host build).
- **Considered:** top-level `sim/` and `test/` beside `main/` (V2-like, but mixes two
  build systems at one level); ESP-IDF's `linux` target for host builds (one build
  system, but preview status and slower).
- **Why:** each build system only sees its own directories; the host build has no
  ESP-IDF headers, so it enforces core portability. ESP-IDF needs `main/` and scans
  `components/`, but does not require `test/`.
- **Build output:** everything generated goes under one ignored `telescope/build/`:
  `esp32/` (idf.py, via the `default` preset in `CMakePresets.json`, including the
  generated `sdkconfig` and a clang-compatible compile database for clangd), `host/`,
  `analysis/`, `docs/`. `idf.py fullclean` empties only `build/esp32`.

### D18. ESP-IDF v6.1.1, C++26, settings in `sdkconfig.defaults` — Decided

- **Chosen:** pin ESP-IDF v6.1.1 (installed with EIM). C++26 (`-std=gnu++26`) on both
  builds: ESP-IDF v6.1's default, matched by the host build. Commit
  `sdkconfig.defaults` with only non-default values; the generated `sdkconfig` is not
  committed.
- **Considered:** v6.0.x or v5.5.x (shorter support); C++23 as first planned (needs a
  per-component override of ESP-IDF's default, for no gain); committing the full
  `sdkconfig` as in V2 (thousands of lines, noisy diffs on ESP-IDF upgrades).
- **Why:** newest stable line has the longest support window; C++26 is the toolchain
  default (no override) and opens newer language features; one language standard
  means code that builds on the host builds on the ESP32; the defaults file shows
  intent.
- **Carried from V2's sdkconfig:** 4 MB flash at 80 MHz, two large OTA slots, 1 kHz
  FreeRTOS tick, stack smashing protection.

### D19. Firmware tooling — Decided

- **Chosen:** clang-format (repository-root `.clang-format`, V2 style: 2-space indent,
  Allman braces, 100 columns), clang-tidy and cppcheck (both run against the host
  and ESP-IDF compile databases), Doxygen (`///` comments as in V2), GoogleTest for
  host unit tests (fetched by CMake).
- **Considered:** Catch2 v3, doctest (no built-in mocking).
- **Why:** carries V2's analysis tooling forward, adds one enforced format; gMock
  suits fakes of the hardware interfaces.

### D20. Apply config live, save explicitly — Decided

- **Chosen:** `ConfigSet` applies changes in RAM only; `ConfigSave` writes the blob to
  NVS and is refused while an axis is moving. Telemetry reports unsaved changes.
- **Considered:** save on every `ConfigSet` (the original D15 shape); a `persist`
  flag on `ConfigSet`; debounced auto-save.
- **Why:** an NVS write pauses flash-resident code on both cores, for up to tens of
  milliseconds. Live PID tuning sends many small changes; saving each one would
  disturb the control loop being tuned. An explicit save happens at a known, safe
  time.

### D21. Elevation limits: limit switches plus accelerometer — Decided

- **Chosen:** two elevation limit switches at the mechanical ends of travel (gated
  like focus); a horizon limit checked continuously against tube elevation from the
  accelerometer, filtered, with implausible samples (magnitude far from 1 g) ignored
  and a Fault if they persist.
- **Considered:** accelerometer only, anchored once at boot (the earlier D12 shape);
  accelerometer only with a tilt margin on the mechanical limits; deferring to
  hardware design.
- **Why:** with a tilted base, elevation relative to the horizon and elevation
  relative to the mount differ by up to the tilt, and the difference changes with
  azimuth. A boot-time anchor cannot protect both. Switches measure the mechanism;
  the accelerometer measures the horizon.

### D22. OTA: `esp_ota_ops` over a TCP stream, with app rollback — Decided

- **Chosen:** after `OtaBegin` (size + SHA-256), the ground station streams the image
  over a dedicated TCP connection; the telescope writes it with ESP-IDF's
  `esp_ota_ops`, which validates the image and its built-in SHA-256, then checks the
  announced hash and switches partitions. App rollback
  (`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`) is on: a new image must confirm itself
  healthy or the bootloader reverts to the previous one.
- **Considered:** `esp_https_ota` with HTTPS and a pinned self-signed certificate
  (V2; certificate management, ~40 KB heap for TLS); `esp_https_ota` over plain HTTP
  (an Espressif "testing only" option); signed app images
  (`CONFIG_SECURE_SIGNED_APPS_NO_SECURE_BOOT`; needs a signing key in every release).
- **Why:** no HTTP client, server, or TLS on either side, and the same socket code runs
  in the simulator. The trust boundary is the Wi-Fi password: anyone on the access
  point can already send motion commands, so TLS on OTA alone would not change that.
  Rollback guards against a bad update stranding the telescope in the field. Signing
  can be added later without changing the transport.
- **As built:** the stream is raw image bytes on TCP port 8004, announced by `OtaBegin`
  and answered with `OtaBeginReply` (the port). The slot is opened when the ground
  station connects, on the OTA task, so the control tick never waits on flash. The
  announced hash is checked over exactly the bytes written. The simulator takes the same
  path with a file-backed slot and re-executes itself to reboot.

### D23. Telescope learns the ground station's address — Decided

- **Chosen:** the telescope sends its UDP streams to the address of the connected
  command client instead of a fixed `192.168.4.2`.
- **Why:** works with any DHCP lease and with `telescope-sim` on `localhost`.

### D24. Whole-telescope fault — Decided

- **Chosen:** any fault, including one axis's lost feedback, puts the telescope in
  Fault: all outputs off until `ClearFault`, which succeeds only once the cause is
  gone.
- **Considered:** per-axis faults (az/el keep tracking while focus is faulted).
- **Why:** simpler supervisor state and stricter behavior. The supervisor already
  gives one permit per axis, so per-axis faults could be added later without changing
  its consumers.

### D25. Horizon limit enforced at runtime only — Decided

- **Chosen:** trajectory upload checks only exact properties (time order, not in the
  past, capacity, ID). The supervisor's permit stops downward elevation at the horizon
  limit while azimuth continues; telemetry reports `horizon_limited`. The ground
  planner keeps plans above the horizon.
- **Considered:** predicting each point's tube elevation at upload from the
  accelerometer plus the axis-angle difference, with a tilt margin.
- **Why:** points are in axis angles relative to power-on and cannot say where the
  horizon is; a prediction would be approximate and could falsely reject points near
  the limit. Runtime enforcement is never wrong. Replaces the "rejected at upload"
  scenario in 06.

### D26. Centering is done on the ground station — Decided

- **Chosen:** the user nudges in the UI; the ground station adds the offset to its
  plan and replaces the buffered points with a splice upload (an append starting
  inside the buffered window replaces the later points; the trajectory keeps
  running).
- **Considered:** a firmware `TrajectoryOffset` command added to every interpolated
  setpoint.
- **Why:** no firmware change, and the offset feeds the mount model as a 1-star sync
  (D33). Cost: a nudge takes effect when the replaced points arrive, not instantly.

### D27. `ManualMove` during a trajectory is refused — Decided

- **Chosen:** refused with `abort trajectory first`; the ground UI may send
  `TrajectoryAbort` + `ManualMove` from one action.
- **Considered:** preempting (the move aborts the trajectory itself).
- **Why:** mode changes stay explicit, with fewer supervisor transitions to test; no
  buffer is discarded as a hidden side effect.

### D28. Hold turns az/el outputs off — Decided

- **Chosen:** in Hold, az/el servos get no pulses (no holding PID, no servo current).
  Leaving Hold, the shaper starts from the measured axis angle.
- **Considered:** active hold (PID holds the latched position); active hold with a
  short "quiet" window for magnetometer readings.
- **Why:** magnetometer readings taken in Hold are free of servo current (05), with
  no extra command. **Risk accepted:** if the gearing is not self-locking, the tube
  can drift in Hold; the drift shows in telemetry as a changing axis angle.
- **Update (2026-12-26):** the mount has no friction pad and no counterweight, so the risk is
  real if the tube is not balanced; the simulator can now show it (`sag_dps`). Hold, Fault,
  Updating and a settled go-to all let an unbalanced tube sag. The tube goes through the horizon
  limit to its stop at −10°, because no output is on to prevent it. The measured angle follows,
  so the orientation stays valid, there is no fault, and the tube can be driven up again. During
  a trajectory the firmware catches it: at 2°/s of sag, even with a center pulse that does not
  hold the load, elevation stayed within 0.52° of its setpoint. Whether the real servo lets the
  tube sag has to be measured (07, Mount).

### D29. Application core contracts: pure step, thin shell — Proposed

- **Chosen:** each component's logic is a deterministic function of its state, its
  inputs, and `now`; components never read `Clock`; components exchange values
  (snapshots, intents, results), never references to each other; config reaches each
  component by value (`apply(section)`); I/O lives in thin shells with no decisions.
  Safety decisions are centralized in the supervisor as per-axis permits. New
  interfaces `FirmwareUpdateTarget` and `LogSource` keep OTA and log forwarding free of
  ESP-IDF; free heap, the one platform figure telemetry needs, is passed in as a value.
- **Considered:** components holding references to each other and reading the clock
  and config directly (simpler wiring, but most logic testable only through
  integration tests).
- **Why:** every decision is unit-testable on the host; only thin shells are left to
  SIL tests and only drivers to the bench. Passing values also defines the only two
  hand-offs a multi-core execution model would need. See `core/00-overview.md`.

### D30. Commands that touch control state are queued intents — Proposed

- **Chosen:** the dispatcher validates shape, then turns such commands into intents
  in a bounded queue; the control loop drains it at the start of the next tick; the
  supervisor decides mode requests and gates in its step with that tick's inputs,
  then second owners are called; the result, stamped with that tick's `now`, is the
  response. Other commands are
  answered at once. One request in flight; a full queue answers `busy`.
- **Considered:** the dispatcher deciding against a published supervisor snapshot.
- **Why:** no race between the check and the mode change; holds under any execution
  model; the response timestamp is the true handling time for time sync. Cost: up to
  one tick of extra latency, far below the time-sync error budget.

### D31. A splice inserts an anchor at `now` — Decided

- **Chosen:** when a `TrajectoryAppend` splice replaces the end point of the segment
  running at `now`, the executor inserts `{now, setpoint(now)}` from the old points
  before the batch.
- **Considered:** replacing the end point alone and letting the shaper smooth the
  jump.
- **Why:** replacing a future point changes the interpolation immediately (points
  `{100, 0°}`, `{110, 10°}` at `now = 104` give 4°; replacing the second with 20°
  gives 8°). The anchor keeps the setpoint continuous and costs one buffer slot.

### D32. The horizon limit is a soft floor with a margin — Decided

- **Chosen:** the supervisor blocks downward elevation at the configured limit, and
  the limit includes a margin for base tilt and stopping distance, measured on the
  bench. Azimuth is never blocked by the horizon rule.
- **Considered:** also blocking azimuth while elevation is horizon-limited.
- **Why:** on a tilted base, azimuth motion can lower the tube, and filter lag and
  coasting add overshoot, so the limit cannot be exact. Blocking azimuth would stall
  trajectories near the limit. The tube dipping slightly below the limit is
  harmless; the elevation limit switches protect the mechanism (D21).

### D33. 1-star sync in V3 — Decided

- **Chosen:** after centering a known object (D26), the user confirms it and the
  ground station stores the remaining per-axis offset in the mount model; later
  go-tos use it. Dropped on reboot, new IMU orientation, or a new axis `epoch`.
- **Considered:** leaving sync for after V3 (the earlier plan in D26).
- **Why:** the centering offset already exists, so the sync is a small ground-only
  addition that removes most of the IMU heading error for the rest of the session.
  No firmware change.

### D34. Lost turn count is decided by the sample gap and reported as an `epoch` — Decided

- **Chosen:** the unwrapper treats the turn count as ambiguous when the time between
  samples × max shaft speed reaches 180°. It then re-seeds from the newest shaft
  angle, bumps the axis `epoch`, and reports `feedbackOk == false` for that tick
  (Fault). The ground station re-calibrates an axis whose `epoch` changed.
- **Considered:** detecting a jump of more than half a turn between two readings.
- **Why:** two readings within one turn cannot show a whole turn between them, so the
  angle change cannot detect it; the time gap can. Axis angles are relative to
  power-on, so a lost turn breaks pointing but not safety (limit switches and the
  accelerometer do not use the axis angle).

### D35. nanopb generator from the system, runtime fetched at the same version — Decided

- **Chosen:** both firmware builds run `nanopb_generator` from Ubuntu's `nanopb` package
  (on developer machines and in CI) and download the nanopb runtime sources at the same
  version, pinned by hash. A `proto` component holds the generated code; CMake stops if
  the installed generator's version differs from the runtime's.
- **Considered:** nanopb's standalone binary release (Linux x86 only, an unvetted
  binary in the build); the Python generator in a CMake-made venv (more moving parts);
  committing the generated code (needs a drift check).
- **Why:** one `apt install` serves both builds and CI, with or without ESP-IDF
  activated; generated code never lives in the repository.

### D36. TrajectoryAbort clears the buffer in every mode — Decided

- **Problem:** points uploaded but never started stay in the buffer, so a later start
  slews the mount toward an old target.
- **Chosen:** `TrajectoryAbort` is accepted in every mode. Outside Trajectory it only
  clears the buffer; mode and outputs are unchanged, and it is idempotent.
- **Considered:** refusing it on the ground; `StartTrajectory` then `TrajectoryAbort` to
  clear (moves the mount); a separate clear command.
- **Why:** the ground station needs a safe way to drop stale points that moves nothing
  and adds no wire command.

### D37. Pure-Rust ephemeris for V3, Skyfield deferred — Decided

- **Chosen:** the `ephemeris` crate computes topocentric apparent az/el in Rust from
  Meeus's *Astronomical Algorithms*: the truncated ELP-2000/82 lunar series, truncated
  VSOP87D for the planets, ΔT, nutation, aberration, parallax and Saemundsson's
  refraction. Targets: Moon, Mercury, Venus, Mars, Jupiter, Saturn. No Python and no
  data files, at build or run time. Amends D3.
- **Considered:** Skyfield through PyO3 (D3): every build machine and CI would need
  Python, `skyfield`, `numpy` and a JPL file, and embedding Python is the hardest
  part of packaging. A Skyfield sidecar (rejected in D3).
- **Why:** these targets need about an arcminute, and the mount model is good to
  degrees, the sync to about 0.5°, so Skyfield's accuracy would go unused. The crate
  is checked against Skyfield (DE440s) within 1′ over 2000–2100, from a reference
  table generated once and committed (`ephemeris/tools/make_reference.py`, not run in
  CI). Skyfield (satellites) can return behind the same `Ephemeris` trait.
- **Update (2026-12-22):** 100 named bright stars (IAU names, from Hipparcos) use the
  pure-Rust ephemeris too, as `Target::Star`: proper motion, precession, aberration and
  nutation, no parallax. They are checked against Skyfield in the same reference table.

### D38. Azimuth axis positive turns the tube clockwise from above — Decided

- **Chosen:** a positive azimuth axis angle turns the tube clockwise seen from above,
  the same sense as sky azimuth (clockwise from true north); elevation positive raises
  the tube. These are the simulator's frames (`telescope/host/sim/include/sim/imu.hpp`),
  and the mount model uses them.
- **Considered:** counter-clockwise positive; leaving the sign to each mount.
- **Why:** the docs left the sign open, and the pointing slice needs one. Matching
  sky azimuth keeps the model simple. On real hardware the axis is made to match with
  the firmware's per-axis `reversed` config.

### D39. Moves end on the side the target moves to — Decided

- **Chosen:** the ground station ends each go-to and nudge of a target by turning every axis
  the way the target moves, and adds a gear play entered by the user when that way differs from
  the one at the sync. The gears stay 6:1 and the firmware knows nothing of gear play.
- **Considered:** always ending in one fixed direction (tracking a target that moves the other
  way undoes it after one hold band); returning to a fixed side at every catch-up while
  tracking (the target would leave the view for seconds each minute); a higher gear ratio (the
  same play at the same wheel radius); correcting in the firmware.
- **Why:** tracking keeps the gears on the side of motion by itself, so the error is constant
  for a whole track and a sync removes it. **Cost:** a go-to takes a few seconds longer, a nudge
  about 6 s, and targets that move the other way need the play measured or a new sync.

### D40. Autofocus sweeps and takes the middle between the flanks — Decided

- **Chosen:** the ground station measures the live view's sharpness over a range of focus
  angles and goes to the middle between the angles, on either side, where it has fallen
  equally. Sharpness is the summed squared brightness steps over the square of the target's
  light. Readings go with the measured focus angle, not the commanded one.
- **Considered:** climbing step by step towards sharper pictures (noise and a flat stretch far
  from focus mislead it, and it reverses the knob, which brings its play in); fitting a curve
  (the shape depends on the target and on optics that are not measured); locking the exposure
  for the run (the telescope does not report what auto exposure chose).
- **Why:** a sweep sees whether there is a peak at all, and the middle needs only that both
  flanks fall alike. **Cost:** up to a minute, during which the target must stay in the
  picture. The telescope ends a focus move within 3° of its target (`focus.hold_band_deg`),
  so the final focus is no closer than that. Steps and thresholds were chosen on the
  simulator; the real focus range and blur are not measured.

### D41. Centring learns how the camera sits from small moves — Decided

- **Chosen:** the ground station finds the followed target in the live view, makes two small
  moves, and fits from them how the camera is turned, whether its picture is mirrored, and its
  scale. Then it moves the target to the middle and syncs. When the target is not in the picture
  it looks around first, in azimuth before elevation.
- **Considered:** entering the rotation and scale by hand (one more thing to measure, and wrong
  as soon as the camera or the eyepiece is turned or changed); steering by trial without a map
  (needs many more moves); plate solving (needs the camera to see faint stars, which is unknown).
- **Why:** the moves cost under 20 s and need no measurement of the optics. Each look is paired
  with the mean of the axis angles measured during it, because an axis may rest anywhere within
  its hold band. The sync takes the path that was shown to go through the target, not the angles
  of the moment.
- **Cost:** the brightest thing in the picture is taken for the target. A star near a bright one
  could be mistaken. How bright planets and stars are to the real camera is not measured, and the
  simulator draws the Moon always full.
