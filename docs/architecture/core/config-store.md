# Config Store

Part of the [application core](00-overview.md).

## Responsibility

Owns the telescope's tunable parameters: defines them once, validates every change
against compiled-in hard bounds, hands each component its section, and loads and saves
the whole configuration as one JSON blob through `SettingsStore`
([02](../02-telescope-firmware.md#configuration), D15, D20).

It does not decide when saving is safe (the [supervisor](safety-supervisor.md) gates
`ConfigSave`), and components never read it directly: they receive their
`ConfigSection` by value.

## Owned state

- The **parameter table** (compile-time): per parameter its name, type, default, hard
  bounds, owning section, and whether it applies live or after reboot.
- The effective configuration (in RAM).
- Source of the boot config (`stored` or `defaults`, with the reason) and the
  "unsaved changes" flag.
- The serialized JSON of the effective config, refreshed on each change, for
  `ConfigGet`.

## Contract

**Operations:**

- `loadAtBoot() → config, source`: `SettingsStore::load`, parse, validate. Falls
  back to defaults if missing or invalid.
- `mergeAndValidate(current, json) → config | reason`: pure. Partial JSON is merged
  onto `current`; the result must pass every rule.
- `set(json) → IntentResult`, `reset() → IntentResult`: queued; on success the
  control loop calls `apply(section)` on each component whose section changed.
- `save() → IntentResult`: queued, after the supervisor gate; serializes and calls
  `SettingsStore::save`.
- `get() → json`: immediate, from the serialized config in the published snapshot
  set (never from the config store's live state, which only the tick changes).

**Inputs:**

| Input | Source |
| --- | --- |
| `ConfigSet`, `ConfigReset`, `ConfigSave` intents | [command dispatcher](command-dispatcher.md) via the [control loop](control-loop.md) |
| `ConfigGet` | dispatcher (immediate) |
| Stored blob | `SettingsStore` |

**Outputs:**

| Output | Consumer |
| --- | --- |
| `ConfigSection` per component | every component with tunables, via `apply(section)` |
| `IntentResult`, including keys that apply after reboot | dispatcher |
| JSON text | config snapshot (for `ConfigGet`), `SettingsStore::save` |

**Snapshot:** config source (and reason if defaults), unsaved changes.

## Invariants

- Every parameter is defined in exactly one place: the parameter table.
- A change is applied **all or nothing**: any invalid key, type, or value rejects the
  whole `ConfigSet` with a reason, and nothing changes.
- Values outside the hard bounds are rejected, never clamped. Config can tighten
  safety values within the bounds, never loosen them.
- Through `ConfigSet`, an unknown key is an error. At boot, unknown stored keys are
  ignored and reported, so a config saved by another firmware version still loads.
  Missing stored keys take their defaults.
- The telescope always boots with a valid config.
- Reboot-only keys are stored and returned by `ConfigGet` with their new value, but
  `apply` is not called for them until the next boot. The response lists them.
- `ConfigSave` writes only when the supervisor allows (Hold or Fault with no focus
  target: no axis is moving), because an NVS write stalls flash-resident code on both
  cores. The control tick that runs the save overruns; with outputs off that is
  harmless, provided the next tick does not misread the gap as a sensor failure:
  the hard lower bounds of the feedback and IMU stale timeouts sit above the
  worst-case save stall, and that stall stays below the axis's turn-count ambiguity
  gap (180° ÷ max shaft speed, [axis](axis.md)). The stall is measured on the bench
  when NVS is first used; the bounds follow from it.

## Variation points

- **New parameters:** one row in the parameter table, one field in the owning
  section.
- **Storage backend:** `SettingsStore` (NVS today, file in simulation).
- **Format:** JSON is the wire and storage format today; the parameter table drives
  both, so another format changes only the serializer.

## Methodology

- Parameter table as `constexpr` data; parse, validate, serialize, and the defaults
  all iterate it.
- JSON via cJSON (bundled with ESP-IDF, plain C, also builds on the host).
- Sections are small value structs, one per component type.

## Testing

**Unit:** pure tests plus the `SettingsStore` fake:

- `mergeAndValidate`: partial merge, every rejection (unknown key, wrong type,
  out-of-bounds low and high), and the whole document rejected when one key is bad;
- boot: missing, corrupt, valid, unknown stored keys, missing stored keys;
- reboot-only keys listed and not applied;
- round trip: serialize → parse gives the same config;
- `save` failure reported, config unchanged.

**SIL only:** config round trip and survival across a simulated reboot from
`ground-core` ([06](../06-testing-and-simulation.md)).

**Bench only:** worst-case NVS save stall (sets the stale-timeout lower bounds above).
