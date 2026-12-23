# Config Store

Part of the [application core](00-overview.md).

## Responsibility

Owns the telescope's tunable parameters: defines them once, validates every change
against compiled-in hard bounds, hands the control loop its sections, and loads and
saves the whole configuration as one protobuf blob through `SettingsStore`
([02](../02-telescope-firmware.md#configuration), D15, D20).

It does not decide when saving is safe (the [supervisor](safety-supervisor.md) gates
`ConfigSave`), and components never read it directly: they receive their section by
value through `apply(section)`.

## Owned state

- The **parameter table** (compile-time, `core/config/config.cpp`): per parameter its
  field path in the `Config` message, hard bounds, and whether it applies live or after
  reboot. The bounds themselves live there.
- The defaults, passed in by the composition root.
- The effective configuration, the configuration loaded at boot (to tell which changes
  need a reboot), and at most one **staged** configuration waiting for the control tick.
- The boot source (`ConfigSource`: `STORED`, or defaults because `NOTHING_STORED`,
  `UNREADABLE`, or `INVALID` with the offending field) and the "unsaved changes" flag.

The store (`core::ConfigStore`) lives on the network task beside the
[dispatcher](command-dispatcher.md), so `ConfigGet` and rejections are answered there
at once; the tick only ever receives whole validated configurations.

## Contract

**Operations:**

- **Boot** (constructor): `SettingsStore::load`, decode, merge onto the defaults,
  validate. Falls back to the defaults if nothing is stored, it does not decode, or a
  value breaks a bound or rule; the source says which.
- `mergeConfig(current, changes) → config | field path`: pure. The fields present in a
  partial `Config` overwrite `current`; the whole result must pass every rule.
- `stage(changes)`, `stageDefaults()`: validate and hold the result, for `ConfigSet` and
  `ConfigReset`. The dispatcher queues it to the [control loop](control-loop.md) as
  `ApplyConfig`, which calls `apply(section)` on every component in the tick.
- `commit() → reboot needed`, `discard()`: on the tick's result. An accepted apply is
  committed (and marked unsaved) even if nobody hears the response; a refusal or
  `busy` discards it.
- `save() → nothing | platform error`: after the supervisor's `CONFIG_SAVE` gate
  accepts a `ConfigSave`, the dispatcher's completion encodes the current config and
  calls `SettingsStore::save`.
- `current()`: the effective config, for `ConfigGet`.

**Inputs:**

| Input | Source |
| --- | --- |
| `ConfigSet`, `ConfigReset`, `ConfigSave`, `ConfigGet` | [command dispatcher](command-dispatcher.md), on the network task |
| Tick results for staged changes and saves | control loop, via the dispatcher |
| Stored blob | `SettingsStore` |

**Outputs:**

| Output | Consumer |
| --- | --- |
| `ControlLoopConfig_t` (whole, validated) | control loop at boot, then `ApplyConfig` |
| Network and GPS boot values (telemetry rate, link silence timeout, GPS stale timeout) | composition root, at boot |
| Field path of a rejection; "reboot required" | dispatcher (becomes the response) |
| `Config` message | `ConfigGet`, `SettingsStore::save` |

**Snapshot:** `ConfigSnapshot_t {source, unsaved}`, read by
[telemetry](telemetry.md) on the same task.

## Invariants

- Every parameter is defined once in the parameter table, with one field in the wire
  message and one in its section struct.
- A change is applied **all or nothing**: any value outside its bounds or breaking a
  cross-field rule rejects the whole `ConfigSet`, naming the first bad field
  (`invalid: az.pid.kp`), and nothing changes.
- Values outside the hard bounds are rejected, never clamped; NaN and ±infinity are
  outside every bound. Config can tighten safety values within the bounds, never
  loosen them.
- The store never claims a configuration the tick did not apply: changes are staged,
  then committed on the tick's result.
- A stored blob from another firmware version still loads: unknown fields are
  skipped, missing fields take their defaults. A `ConfigSet` field this firmware does
  not know is skipped too (protobuf's rule), not rejected.
- The telescope always boots with a valid config.
- Reboot-only values (per axis `gear_ratio`, `reversed`, `duty_min`, `duty_max`; the
  network's `telemetry_rate_hz` and `link_silence_timeout_us`; the GPS's
  `stale_timeout_us`; the log forwarder's `min_level` and `lines_per_step`) are stored and returned by `ConfigGet` with their new value, but
  take effect at the next boot. The response says a reboot is needed.
- `ConfigSave` writes only when the supervisor allows (Hold or Fault with no focus
  target: no axis is moving), because an NVS write stalls flash-resident code on both
  cores. The write runs on the network task, but the stall reaches the control tick
  too; with outputs off that is harmless, provided the next tick does not misread the
  gap as a sensor failure: the hard lower bounds of the feedback and IMU stale
  timeouts sit above the worst-case save stall, and that stall stays below the axis's
  turn-count ambiguity gap (180° ÷ max shaft speed, [axis](axis.md)). The worst
  of about 260 saves on the bench (2026-12-14), enough to make NVS recycle its pages,
  took 26.5 ms. Both lower bounds are 60 ms: twice that, rounded up, which also covers
  the 20 ms between IMU samples. The feedback capture interrupt keeps running through
  the stall (`CONFIG_MCPWM_ISR_CACHE_SAFE`); without that, the edges missed during it
  read as one long, invalid period and a save could fault healthy feedback.

## Variation points

- **New parameters:** one field in `proto/config.proto`, one in the owning section,
  one row in the parameter table.
- **Storage backend:** `SettingsStore` (NVS today, file in simulation).

## Methodology

- Parameter table as `constexpr` rows; merge, validation, wire conversion, and the
  reboot check all iterate it. Per-axis rows are written once and run for each axis.
- Cross-field rules after the bounds, per axis: `duty_max > duty_min`,
  `period_max_us > period_min_us`, `max_speed_dps ≥ min_speed_dps`,
  `max_offset_us > deadband_us`, `center_us ± max_offset_us` within 1000–2000 µs, `settle_tolerance_deg ≥
  hold_band_deg`; each reported by the field the rule constrains.
- Wire and storage format: nanopb, plain `pb_encode` with no length prefix, into a
  fixed buffer of `starfinder_Config_size`. No heap.

## Testing

**Unit:** pure tests plus the `SettingsStore` fake (`config_test.cpp`,
`config_store_test.cpp`, the dispatcher's config tests):

- merge: partial change, every bound low and high, non-finite values, cross-field
  rules, the whole change rejected when one field is bad, the longest path fits;
- boot: nothing stored, garbage, a stored value out of bounds, valid, missing fields;
- stage, commit, discard, reset; reboot-only values reported;
- round trip: `toWire` → merge gives the same config; save then reload;
- `save` failure reported, config unchanged and still unsaved.

**SIL only:** config round trip and survival across a simulated reboot from
`ground-core` ([06](../06-testing-and-simulation.md)).

**Bench only:** worst-case NVS save stall (sets the stale-timeout lower bounds above).
