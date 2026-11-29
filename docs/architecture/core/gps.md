# GPS

Part of the [application core](00-overview.md).

## Responsibility

Reads NMEA sentences from the GPS UART and publishes fix status, position, and UTC.
The ground station uses position for Skyfield and UTC as a cross-check of the laptop
clock ([05](../05-pointing-and-time.md#time)). The telescope itself never uses UTC.

## Owned state

- The NMEA parser (TinyGPSPlus-ESPIDF fork).
- Last fix and the time it was received.
- `ConfigSection`: fix stale timeout.

## Contract

**Step:** `step(now)`: reads what `ByteStream` has (bounded per call), feeds the
parser, updates the snapshot. Runs outside the control tick.

**Inputs:**

| Input | Source |
| --- | --- |
| NMEA bytes | `ByteStream` |
| `now` | caller |

**Outputs:**

| Output | Consumer |
| --- | --- |
| GPS snapshot `{fix, lat, lon, alt, utc, age}` | [telemetry](telemetry.md) |

## Invariants

- `fix` is reported only for a valid fix no older than the stale timeout; otherwise
  `no fix` and position and UTC are marked invalid.
- A step reads at most a bounded number of bytes, so it never runs long.
- Malformed sentences are dropped by the parser's checksum; they never change the
  snapshot.

## Variation points

- **Parser:** the adapter hides the library. Replacing it (e.g. a small hand-written
  RMC/GGA parser) changes the adapter only.
- **Receiver:** another GPS module that speaks NMEA needs no change; a binary protocol
  (UBX) replaces the parser.

## Methodology

- Thin adapter over TinyGPSPlus: copy its values into the snapshot after each feed.
- **Open:** the fork must build in the host build (no ESP-IDF headers). Check this
  when adding it. If it does not, vendor the parser without its ESP-IDF glue, or write
  a small GGA/RMC parser.

## Testing

**Unit:** replay recorded NMEA files through the `ByteStream` fake in chunks of
different sizes (sentences split across reads): fix acquired, fix lost, no fix,
bad checksum, stale fix after the timeout.

**SIL only:** scripted NMEA from the simulator scenario reaching the ground station
(no-fix case included).

**Bench only:** nothing in this component. UART wiring and real-sky reception are
platform and hardware checks.
