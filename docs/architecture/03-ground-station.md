# 03 — Ground Station

A native desktop application for the laptop at the telescope. Rust, with an
[egui](https://github.com/emilk/egui) (eframe) UI. Sky positions come from a pure-Rust
ephemeris (Meeus series, D37). Runs fully offline.

![Ground station structure](diagrams/ground-station.svg)

## Why this shape

- **One native binary, one primary language.** Replaces V2's Dash + Quart + websocket
  bridge. egui redraws every frame, which suits live telemetry plots and camera frames.
- **A pure-Rust ephemeris.** The Moon and the bright planets to about an arcminute,
  with no Python and no data files (D37, amending D3). Everything goes through the
  `Ephemeris` trait, so Skyfield can return later for satellites.
- **Headless core.** All logic lives in `ground-core`; the UI is a thin shell. This is
  what makes end-to-end testing against the simulator possible.

## Crates (Cargo workspace `ground/`)

| Crate | Contents |
| --- | --- |
| `proto` (generated) | Package `starfinder-proto`: Rust types generated from `proto/*.proto` with `prost` (compiled by `protox`, so no `protoc` is needed) |
| `ephemeris` | The `Ephemeris` boundary and its Meeus implementation (`Meeus`); when a target sinks below an elevation (`events::next_below`) |
| `ground-core` | Session, link, time sync, mount model, planner, telemetry store, camera, focus, config, OTA, logs. No UI dependencies. |
| `ground-ui` | egui application: panels, plots, camera view, controls. Depends on `ground-core`. Produces the executable. |

## Modules in `ground-core`

| Module | Responsibility |
| --- | --- |
| **Link** | TCP command client (request/response, protobuf, length-prefixed); UDP receivers for telemetry, logs, live view; reconnect handling. |
| **Time sync** | Maintains the `telescope_clock ↔ UTC` mapping from command round trips; detects telescope reboots (clock jumps back) and re-syncs. See [05](05-pointing-and-time.md). |
| **Telemetry store** | Latest values plus bounded history for plots. |
| **Mount model** | Maps axis angles ↔ sky az/el. V3: rough orientation from IMU heading and tilt plus encoder angles, refined by a 1-star sync. Replaceable boundary. |
| **Planner** | Target → trajectory of axis-angle points in telescope clock. Samples ephemeris at a coarse step, converts through mount model and time sync, keeps the telescope's buffer topped up while tracking (rolling trajectory). Also simple go-to (slew-and-hold). Keeps plans above the horizon: the telescope does not check points against the horizon at upload, it only stops elevation at the limit at runtime. Checks each plan's axis rates and accelerations against the telescope's caps before upload and reports any stretch it cannot follow (below). Applies the user's centering offset (below). |
| **Camera** | Assembles live-view frames for display; runs still captures and saves them to disk with metadata (time, pointing, focus position). Autofocus (`ground-core::autofocus`): sharpness of the live view → focus commands. |
| **Focus** | Manual jog / go-to; reports position and limit state. |
| **Config** | Download the telescope's config (`ConfigGet`), edit, push changes live (`ConfigSet`), save them on the telescope (`ConfigSave`), save/load config files on the laptop, show differences between them. |
| **OTA** | Streams a firmware image to the telescope over TCP after `OtaBegin` (`ground-core::ota`). |
| **Logs** | Receives and stores telescope log lines. |
| **Session** | Owns the above, exposes a command API (track target, manual move, capture, …) and an observable state for the UI and for tests. |

Concurrency: a `tokio` runtime inside `ground-core` handles networking and
background work; the UI thread reads state snapshots and sends commands over
channels. (Builder's call on exact mechanism.)

**Built so far** (see [`ground/README.md`](../../ground/README.md)): the `proto` and
`ephemeris` crates, `ground-core` and `ground-ui`, tested against `telescope-sim`:

- **Session**: `Session::connect` binds the telemetry socket, connects over TCP and
  exchanges `Hello` (protocol version must be 1). Commands from any number of clones go
  through one task that owns the connection, one request in flight; `request` plus
  `manual_rate`, `manual_go_to`, `manual_stop`. State (link, Hello versions, time sync,
  latest telemetry and counters) is published on a `tokio::sync::watch` channel.
- **Link**: idle `Ping` every 1 s, well under the telescope's 3 s silence timeout; a
  response missing after 2 s, an EOF, or bytes arriving with no request outstanding lose
  the link. The session then goes to `LinkState::Reconnecting { since, attempts, reason }`
  and the command task redials every `SessionConfig::reconnect_period` (1 s), each dial
  bounded by the request timeout, then repeats `Hello` and the protocol check. It keeps the
  same `Session`, time sync and telemetry task; telemetry keeps being received meanwhile.
  A request queued or in flight when the link drops, and any made while reconnecting, fails
  at once with `SessionError::Reconnecting`. `SessionState::reconnects` and `last_reconnect`
  (`down_for`, `rebooted`) record each recovery. The link is `Closed` only after `close()`,
  when every clone is dropped, or when the redial finds another protocol version.
- **Time sync**: every response is a sample; the estimate uses the smallest round trip of
  the last 16; a telescope clock going backwards clears the window and counts a reset.
- **Telemetry**: one task receives datagrams from the telescope's IP only (port 8001 by
  default) and decodes them. It counts datagrams that fail to decode and failed
  receives, and drops (and counts) a datagram older than the telemetry it already holds,
  so reordering on Wi-Fi never shows an older position. Telemetry sent before a link
  drop that arrives late is not kept apart: after a reconnect that found a reboot, a
  datagram stamped later than the new boot clock allows is from before the reboot, and
  is dropped and counted in `telemetry_out_of_order` (neither stored nor broadcast);
  without a reboot it is judged like any datagram, dropped within the 1 s reorder window
  behind the held one and otherwise accepted as the current state.
- **Logs**: the session binds a second UDP socket (`SessionConfig::logs`, port 8002 by
  default; `UdpBind::Socket` takes one already bound) and one task receives from the
  telescope's IP only, one `LogLine` per datagram. Each is broadcast as a
  `ReceivedLogLine` (`text`, `truncated`, laptop arrival time) to every
  `Session::log_lines()` subscriber (capacity 1024; a subscriber that falls behind gets
  `Lagged(n)`). A datagram that does not decode is counted in `log_decode_errors`. Like
  telemetry, the task and socket belong to the session: they keep running across
  reconnects and stop only when the session closes (`close()` returns with the port
  free). The telescope keeps sending while its link is Silent (until its 3 s timeout)
  and the session starts reconnecting after the 2 s request timeout, so lines can still
  arrive while it is reconnecting, and the first lines of a new link follow `Hello`.
  If the log port cannot be bound (`UdpBind::Addr` only; `Socket` stays strict), the
  session connects without a log task and records the reason in
  `SessionState::log_bind_error`; the controller logs one warning, so a busy 8002 never
  stops the user commanding the telescope.
- **Live view**: a third UDP socket (`SessionConfig::live_view`, port 8005 by default,
  bound and kept like the log socket; a busy port sets
  `SessionState::live_view_bind_error`) receives `LiveViewChunk`s from the telescope's IP
  only. `camera::live_view::Reassembler` puts frames together from chunks in any order and
  publishes only whole ones, newest first: an older incomplete frame is dropped once a
  newer one is complete. Because frame IDs start again when the telescope reboots, an ID
  16 or more behind the last shown, or any ID after 2 s of silence, starts a new sequence.
  `Session::live_view_frames()` watches the latest frame; `SessionState::live_view` counts
  shown and dropped.
- **Camera** (`ground-core::camera`): `configure`, `live_view`, and `capture`, which asks
  for a photo, connects to the port in the reply, and takes exactly the announced bytes
  within 15 s; a short stream or another photo's ID is an error. `save` writes
  `YYYY-MM-DD_HH-MM-SS_<target|untracked>.jpg` (laptop local time; `-2`, `-3`… on a
  collision) through a `.part` file, with a `.json` of the same name beside it: UTC,
  target and its geocentric apparent RA/Dec, axis angles, focus, exposure, gain, capture
  ID and firmware version. If only the `.json` fails, the photo is kept and the error
  says so.
- **Centring** (`ground-core::centre`, D41): `spot` finds the target in a frame, `places` says
  where to look for it, `CameraMap` is how the camera sees moves of the telescope, and `centre`
  runs them on a session. It moves the track through the `Steer` trait, which the controller
  implements with the same path replacement as a nudge.
- **Autofocus** (`ground-core::autofocus`, D40): `sharpness` turns a frame into one number,
  `Search` picks the focus angles to measure, and `autofocus` runs both on a session. A first
  pass measures every 12° up to 60° either side of the start; while the sharpest reading is not
  between two lower flanks, further passes of 60° follow on the open side, up to 240° or a
  limit switch. A last pass measures every 5° around the sharpest reading, and the result is the
  middle between the two flanks. At each angle the run waits until the move has ended, skips
  two frames and takes the middle of the next three. Every pass, and the final move, starts
  15° below and turns Out (+), so play in the knob cancels. The final focus must be at least
  60 % as sharp as the best reading; it is tried twice. When nothing is found, focus returns to
  the start. A run takes about 35 to 60 s, and longer when it
  has to look through the whole travel.
- **Tracker** (the planner's rolling trajectory, without the planning):
  `Session::track(path, config)` follows a `Path` (axis angles at a UTC time; `Sweep`
  and `Point` so far). It first sends `TrajectoryAbort` to clear stale points, uploads
  the first `lead` of points (batches of at most 32, on a grid of `step` in telescope
  time, the first one a margin ahead of now: twice the round trip, at least
  `min_margin`), starts the trajectory, and then tops the buffer up to `lead` whenever
  less than `refill_below` is left. Defaults: `step` 1 s, `lead` 60 s, `refill_below`
  30 s, `min_margin` 200 ms. An upload rejected with `POINT_IN_PAST` is retried once,
  from twice the margin. The config must have `lead` above `min_margin` and
  `refill_below` at least `step` plus `min_margin` (below `lead`, and within the
  buffer). `replace_path` splices a new path into the buffer without stopping;
  `stop()` stops topping up, then aborts. Progress (phase, uploads, retries, buffered
  horizon, last error) is published on a `watch` channel, and `finished()` says why the
  track ended: `Completed` (a finite path's end passed and the telescope went to Hold),
  `Stopped`, `TelescopeEnded { mode }` (the telescope left Trajectory on its own, for
  instance after an abort from elsewhere or a fault, including a fault after a finite
  path's end; the tracker never restarts it), `LinkClosed`, or `Failed`. Leaving
  Trajectory counts only from telemetry received after the start, once telemetry has
  shown Trajectory or 500 ms have passed. An end the telescope shows wins over a stop
  that comes with it. `stop()` sends `TrajectoryAbort` whenever the link is up, even
  after the track ended (the end then stays as it was): the telescope may still run
  buffered points, and outside Trajectory the abort only clears the buffer. It skips
  the abort only when the link is closed (the telescope runs out its buffer) or another
  track has started since. On `Failed`, and when `track` fails after the clear-first
  abort, the tracker also sends a best-effort `TrajectoryAbort` while the link is up,
  so accepted points never run with nothing topping them up; a failed abort shows only
  in `last_error`. One track per session at a time, and none while the telescope
  already runs a trajectory. A running track holds a clone of the session, so the
  session stays open until the track ends, even with every other handle dropped.
  Disconnecting means `close()`, not dropping handles: `close()` ends a running track
  as `LinkClosed`, while an infinite track with every handle dropped keeps the link and
  the motion going until the process exits.

  A dropped link does not end a track. The phase becomes `Waiting` (the path and what
  was uploaded are kept; an upload that fails with `Reconnecting` is never `Failed`),
  and top-ups pause. Once the session is connected again and telemetry from after the
  reconnect has come, the track decides by what the telescope did meanwhile: a clock
  reset (reboot) ends it `TelescopeRebooted`; a finite path whose end has passed ends
  `Completed`; mode Trajectory resumes, splicing the path in from the margin on (in case
  an upload cut off by the drop was applied after all) and topping up from there; Hold
  with the last uploaded point at or before the telescope clock restarts the same path
  as a fresh start (clear, upload, `StartTrajectory`); any other mode ends it
  `TelescopeEnded { mode }`. A drop before `StartTrajectory` was acknowledged, the
  clear-first abort included, redoes the whole start inside `track` (which then returns
  once the link is back); if the telescope rebooted meanwhile, `track` fails with
  `TrackError::TelescopeRebooted` and starts nothing on it. Telemetry
  seen during or just after a drop is not judged as the telescope leaving Trajectory.
  `replace_path` while waiting keeps the new path for the resume. `stop()` wins over
  all of this: if the abort fails with `Reconnecting`, or the link is being redialled
  (including the moment the link has died but `Reconnecting` is not yet published), it
  calls `Session::stop_when_reconnected()` and retries every 50 ms until the session
  takes it or a direct abort succeeds; the track ends `Stopped` without waiting for
  the link and is never resumed.

**Ground UI** (`ground/ground-ui`, run with `cargo run -p ground-ui`): an egui/eframe app
over a controller. The controller is a tokio task that owns the `Session` and the tracker;
the egui thread only renders a `Snapshot` (published on a `watch` channel) and sends
`Intent`s over a channel, so no UI code touches the session. Render functions are pure:
snapshot and page state in, intents out.

- **Window**: a header on every page (connection fields and Connect/Disconnect, Start
  simulator, mode, orientation state, a GPS-vs-laptop UTC warning, a Stop button) above a
  tab bar: Overview, Pointing, Motion, Camera, Telemetry, Log, Config, Firmware.
- **Look** (`app/theme.rs`, the only place with colours and fonts): dark whatever the desktop
  prefers. Each area is a card boxed by a line of at least 3:1 contrast, and text has at least
  4.5:1. Amber marks what is selected or commanded, red is kept for danger, and only Stop is
  filled red. Orbitron (titles), Space Grotesk (text) and JetBrains Mono (values) are bundled
  in `assets/fonts`, each with its licence (SIL OFL 1.1).
- **Overview**: status, small az/el plots with the angles in large figures, the track and the
  last log lines.
- **Motion**: rate or step jogs (a Rate/Step toggle), go-to, a test sweep and a nudge, with
  az/el plots of path, setpoint, measured angle and error. Arrow keys jog while the Motion
  page is shown: up and down for el, right for az +, left for az −. Az + turns the tube
  clockwise seen from above (D38).
- **Camera**: the live-view picture with its on/off box and frame counts; auto exposure, or
  sliders for exposure (logarithmic, over the sensor's range) and gain; the folder for
  photos; **Take photo**, its outcome and the last photo. The settings and the folder are
  remembered between runs. The controller keeps what the user chose and brings the
  telescope to it: settings, then live view (5 frames per second), after every connect,
  reconnect and failed update, and again once the telescope can take a request it refused
  as busy or updating. One request runs at a time, and of changes made meanwhile only the
  latest is sent. A photo pressed after a change waits for that change. Take photo needs a
  connection, a folder, no update and no photo in progress. A photo is decoded before it is
  saved; one that does not decode is reported failed and not saved. Decoding runs off the
  UI thread. Live view left on by an earlier session is turned off.
  **Autofocus** turns live view on and runs as a task of its own; the button becomes **Cancel
  autofocus** and the page shows how many angles were measured and the sharpest so far, then
  the focus angle or why it failed. It needs what a go-to needs, no update and no photo in
  progress; a running track goes on. Nudges and photos are refused meanwhile. Cancel stops
  focus only. Stop, Orient, turning live view off, a lost link and a telescope reboot end the
  run too; the focus stop is sent once its task is gone, so no move of it can follow.
- **Pointing**: the orientation (heading, tilt, bias fit residual, when) and **Orient**;
  the targets (Moon, Mercury, Venus, Mars, Jupiter, Saturn) with their az/el from the
  GPS fix, refreshed every second, and a **Go** for each, greyed outside the reachable
  elevations (horizon limit + 2° to 80°); below them a **Stars** section with the named
  stars in that range (name, elevation, azimuth, magnitude, **Go**), sorted by name,
  with a **filter** box that keeps the names containing its text, ignoring case; the
  sync offsets with **Sync on *target*** and **Clear sync**. Go goes to the target and
  follows it until it leaves the telescope's reach, by setting or by climbing past 80°
  (a star that does neither, until you Stop), as a track: the Motion page's plots and
  nudges work on it as on a sweep. Sync replaces the running path with the synced one;
  the nudges are then in the sync and start again from zero. Go and nudges end from the
  side the target moves to ([05](05-pointing-and-time.md)), and Sync stays greyed until
  they have. **Gear play** takes the measured play of each axis (0 to 0.6°, kept between
  runs, used from the next Go or Sync). **Centre and sync** finds the target in the live view,
  which it turns on, brings it to the middle and syncs; the page shows how far it is, and
  **Cancel centring** ends it with the track going on. Meanwhile other moves, Sync, Autofocus and
  photos are refused; Stop ends it and the track. A run that fails goes back to where it started
  and leaves the sync alone. A button the controller
  would refuse is greyed and its hover says why. Orient is refused without a fix, while
  a jog is held, a stop is unconfirmed or a track runs; Go for the same reasons, and
  also without an orientation, while a track runs (Stop first), or when the plan check
  refuses (its text shown as is) or the target leaves the telescope's reach within 5
  minutes; Sync while a jog is held or a stop is unconfirmed, and unless the axes have
  settled. While Orient runs every move is refused, and Stop cancels it (the mount is
  stopped). Orient's limits come from a `ConfigGet` at its start and are kept until the
  next Orient.
- **Telemetry**: every field of the latest telemetry (uptime, mode, fault, axes, trajectory, GPS,
  IMU, camera, system, link stats), the time sync estimate and the session counters. **Log**: the controller's log, newest first,
  filtered by kind (info, command, rejected, warning, telescope). Telescope lines
  (`LogKind::Telescope { level }`, the level from the leading `E`/`W`/`I`/`D`/`V (` prefix, else
  info; a line the telescope cut ends with `…`) come from the session's `log_lines()`, which the
  controller subscribes to on every new session and keeps across reconnects. Their errors and
  warnings are drawn in the app-warning colour. The history is the newest 10,000 entries
  (`ControllerConfig::log_capacity`), kept in the controller across sessions; the page says how
  many older ones were discarded, and, when telemetry's `log_lines_dropped` is nonzero, how many
  lines the telescope dropped. The snapshot shares the history (`LogView`, an `Arc<[LogEntry]>`
  rebuilt only after it changed). **Save** writes the whole history, including entries the filter
  hides, to `$XDG_DATA_HOME/starfinder/logs/log-YYYYMMDD-HHMMSS.txt` (else
  `~/.local/share/...`; `~/Library/Application Support` on macOS, `%APPDATA%` on Windows),
  one line per entry, `2026-12-22T17:14:26.123Z telescope W W (5) event: …`: laptop UTC time to
  the ms, `app` or `telescope`, kind or level letter, text. The path, or the error, is logged.
  Tests inject the folder (`ControllerConfig::log_dir`). The UI's own simulator gets a free
  log port (`--log-port`) that its session binds.
- **Firmware**: pick an image file (`telescope.bin`; the page reads its version and
  SHA-256 and shows both), then **Update**, enabled only with an image loaded, a connected
  link and the telescope in Hold. **Update** reads the file again, so a rebuild since the
  load is what gets sent (a file that no longer loads refuses the update and shows why).
  `ground_core::ota::update` sends `OtaBegin`, streams the image to the port in
  `OtaBeginReply` and shows progress (sending, rebooting, done). It ends `Done` when the telescope reconnects after its reboot confirmed, booted pending
  verification (`booted_pending_verify`) and running the image's version; `RolledBack`
  when it confirmed an image that was not pending or another version; or the failure the
  telescope reports (`last_ota_failure`, e.g. hash mismatch, or a dropped command link)
  once back in Hold, also after a reconnect. The page
  shows what is running and whether it is confirmed. The path is remembered between runs.
- **Config**: the page edits every telescope parameter. The field table
  (`ground_core::config_fields`) has one row per leaf of `Config`: dotted proto path, type, unit
  (from the name's suffix), and whether the telescope applies it only at its next boot. It holds
  no bounds; the telescope checks those and the page shows its rejection beside the field. The
  config is loaded at every connect and reconnect. Edits are staged per field (text parsed for
  type and sign only; an entry that does not parse shows inline and is not staged), then **Apply**
  sends them in one `ConfigSet`. **Save** stores the running config on the telescope; **Reset to
  defaults** (confirmed) and **Reload** are there too. The page marks unsaved changes, reboot-only
  fields and "reboot needed", and a staged value the telescope changed under it ("changed on
  telescope"). **Export** writes the telescope's values to `<name>.toml` and **Import** stages what
  a file changes; neither sends anything until Apply. The files are in `starfinder/config` beside
  `starfinder/logs`. The page sends one config request at a time over the session's FIFO request
  queue, so a stop waits behind at most one config request: one round trip on a live link, up to
  the request timeout on a dying one.
- **Live values** are shown only while connected; after a disconnect the snapshot keeps the
  last telemetry and the pages dim it.
- **Reconnecting**: when the session loses the link the header shows `Reconnecting… (N s)`
  (hover: the attempt number) and the log `link lost: <reason> — reconnecting`; Disconnect
  gives the session up. Held jogs are released and Orient is aborted (`orient: aborted —
  link lost`), each with a stop; neither is resumed. An Orient request that fails with
  `Reconnecting` before the controller has seen the drop aborts it the same way, once.
  Orient's own stop follows the same rule as `Tracker::stop()` (queued with the session
  while the link is down). The controller refuses moves, tracks and
  Orient (logged `reconnecting`; the Pointing page greys its buttons with that reason). **Stop is not**: with a track it goes through
  `Tracker::stop()`, which waits for the link by itself; without one, or while a track is
  still starting, the controller tries the stop directly and, if the link is down
  (`SessionError::Reconnecting`), calls `Session::stop_when_reconnected()`, asking again
  every 50 ms until the session has taken it. A queued stop stays unconfirmed (STOP NOT
  CONFIRMED) until telemetry received after the reconnect shows the telescope neither
  jogging nor on a trajectory; the session sends it before anything else. On return the
  log says `reconnected after N s`, with ` (telescope rebooted: orientation and sync
  dropped)` after a reboot. A running track resumes by itself (`track resumed`, or `track
  restarted from Hold` when the telescope ran out its buffer), or ends `telescope
  rebooted`. A reconnect alone keeps the orientation and the sync.
- **History**: the controller takes every sample from the session's telemetry broadcast
  (not the latest-state `watch`), so the plots and the history have every sample; samples
  it misses by falling behind are counted (`telemetry lagged`, with the other counters).
  The plots break the line where two samples are more than 1 s apart.
- **Stop**: Space is Stop on every page, except while a text field has focus; Esc is Stop
  always, also while typing. Both keys are consumed, so they never press a focused button,
  and a frame with a Stop sends nothing that starts motion. A Stop that is not accepted is
  retried until it is, and the header shows STOP NOT CONFIRMED meanwhile; step, go-to and
  track sweep are refused (and greyed out) until it is accepted. A step, go-to or track
  start that fails right after a rate jog sends a stop. Losing window focus and changing
  page release a held jog (a go-to or a running track goes on); closing the window stops
  motion and waits for the stop to be accepted (up to 1 s).
- **Focus**: `ground-core::focus::Focuser` (one per session) sends focus go-tos. A nudge
  goes to the last target while a move is active, else to the measured angle, plus or minus
  the step (Fine 2°, Medium 10°, Coarse 45°; In is negative), so quick nudges add up. The
  target is dropped when the move ends, a limit switch shows, the focus epoch changes, the
  telescope reboots or a nudge is refused; targets are not clamped. A nudge toward an active
  limit switch is not sent. The controller runs one focus request at a time and adds up
  nudges pressed meanwhile into one. `[` is In and `]` is Out with the selected step, and
  Shift makes it Coarse; both work on every page except while a text field has focus, and
  only a fresh press counts, so a held key nudges once. Known limit: on layouts where `[`
  and `]` need AltGr (reported as Ctrl+Alt, e.g. German on Windows) the keys do not nudge;
  the buttons do. The Motion page's Focus section
  shows the angle (and the target while moving), the limit switch, and the last error, with
  **In (−)** and **Out (+)** buttons and the step choice (kept for the app's run only); it
  is greyed out when not connected, and nudges are refused while Orient runs.
- **Stop and focus**: Stop sends the focus stop (`jog_deg: 0`) after the az/el stop, when
  a focus move may be active (a setpoint in telemetry, a held target or a focus request in
  flight). It runs in a task of its own, started with Stop, that waits for the az/el stop
  and then retries the focus stop until the telescope accepts it; a later move does not end
  it, and any refusal does. With the link down, the session's queued stop carries it.
  Exit and closing the session send no focus stop: a focus go-to settles at its target by
  itself. Orient stops focus first, as its quiet reading needs the focus servo unpowered.
- **Jog watchdog**: a rate jog stays alive only while the UI sends a heartbeat each frame.
  If none arrives for 250 ms (the UI hung, or the window is gone), the controller stops
  the jog itself.
- **Start simulator** starts `telescope-sim` on free ports and connects to it; the address
  fields are left as they were. It finds the binary at `TELESCOPE_SIM`, else `telescope/build/host/sim/telescope-sim`, and
  names the build command when it is missing.

- **Pointing** (`ground-core::pointing`, design and figures in
  [05](05-pointing-and-time.md#mount-model)): `orient` (spin, hard-iron fit, quiet
  reading, solve the base's orientation; every exit after the spin was commanded stops
  the mount, through `stop_when_reconnected` while the link is down), `declination_deg` (WMM2025), `SkyPath` (a target
  in axis angles, with the sync, the nudge and the gear play), `Landing` (a path entered
  from the side its target moves to), `check_plan` / `plan_end` (reachable
  elevation, axis rates and accelerations from `ConfigGet`), `settled_axes` and
  `sync_offset`. Tested against a geared `telescope-sim` in
  `ground-core/tests/pointing_sim.rs`.

Known limits: a nudge's boundary is plotted at the time the nudge was accepted, not when
the path splice takes effect.

## Duties that follow from the firmware design

The [application core](core/00-overview.md) keeps the telescope simple, which puts a
few duties on the ground station:

- **Plan above the horizon.** Trajectory points are not checked against the horizon
  at upload. A plan that dips below it makes elevation stop at the limit (telemetry
  flag `horizon_limited`) while azimuth continues.
- **Centering by re-plan.** Rough IMU pointing often leaves the object off-center.
  The user nudges in the UI; the planner adds the offset to its plan and replaces
  the buffered points with a splice upload (`TrajectoryAppend` starting inside the
  buffered window), without stopping the trajectory.
- **1-star sync.** Once the object is centered, the user confirms it; the offset
  becomes a mount-model correction, so later go-tos start closer
  ([05](05-pointing-and-time.md#mount-model)).
- **Plan only what the telescope can follow.** The telescope caps slew rate and
  acceleration, so a plan that needs more falls behind without an error. Near the
  zenith the azimuth rate grows as 1 / cos(elevation). The planner checks the plan's
  rates and accelerations against the caps (from `ConfigGet`) before upload, and the
  UI shows the stretch that cannot be tracked instead of uploading it silently. The
  point step is chosen so linear interpolation stays within an angular tolerance.
- **Stop before manual moves.** The telescope refuses `ManualMove` during a
  trajectory (`abort trajectory first`). The UI sends `TrajectoryAbort` then
  `ManualMove` from one user action.
- **Take orientation readings while quiet.** Hold turns az/el outputs off, but focus
  can still move; magnetometer readings are used only in Hold with focus idle, after
  a settling time, once successive readings agree
  ([05](05-pointing-and-time.md#mount-model)).

## Ephemeris boundary

```text
trait Ephemeris: Send + Sync {
    fn topocentric(&self, target: Target, utc: SystemTime, observer: &Observer) -> Horizontal;
    fn apparent(&self, target: Target, utc: SystemTime, observer: &Observer) -> Horizontal;
}
```

`topocentric` is the airless place, `apparent` adds refraction; azimuth is clockwise from
true north. A target is a `Body` (Moon, Mercury, Venus, Mars, Jupiter, Saturn) or a
catalog star (`Target::Star(StarId)`, 100 IAU-named stars); the observer is the GPS
location. Nothing about the telescope or mount crosses this boundary.

The `Meeus` implementation (D37): truncated ELP-2000/82 for the Moon, truncated VSOP87D
for the planets, ΔT, nutation, aberration, topocentric parallax and Saemundsson's
refraction, with UTC taken as UT1. Named bright stars (D37, 2026-12-22) use the same
pipeline from a compiled-in catalog. It is within 1′ of Skyfield (DE440s) over
2000–2100, checked against a committed reference table (`ephemeris/tests/reference.rs`;
the table is made once by `ephemeris/tools/make_reference.py`, not in CI).

A Skyfield implementation (PyO3, JPL ephemeris files, satellites from TLEs) can come
later behind the same trait.

## Packaging (offline)

The installed app is the Rust executable alone: the ephemeris and the magnetic model
are compiled in. No network access is needed at runtime beyond the telescope's access
point.

If Skyfield returns (D3), the app would also ship a self-contained Python runtime with
pinned `skyfield` and `numpy` and its data files, set up never to download; embedding
Python is then the fiddliest part of packaging.

## UI

One window with a header on every page and a tab bar of eight pages: Overview, Pointing, Motion,
Camera, Telemetry, Config, Firmware and Log. Each is described under **Ground UI** in
[Modules in `ground-core`](#modules-in-ground-core).
