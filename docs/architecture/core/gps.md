# GPS

Part of the [application core](00-overview.md).

## Responsibility

Reads NMEA sentences from the GPS UART and publishes the position, altitude, and UTC of
the last fix. The ground station uses position for Skyfield and UTC as a cross-check of
the laptop clock ([05](../05-pointing-and-time.md#time)). The telescope itself never uses
UTC.

## Owned state

- The NMEA parser, with the sentence received so far.
- The latest RMC and GGA readings, the last fix, and the time it was received.
- `ConfigSection`: fix stale timeout, read at boot.

## Contract

**Step:** `step(now)`: reads what `ByteStream` has (bounded per call), feeds the
parser, updates the fix and its age. The network task calls it once per pass, before
telemetry; the control tick is not involved.

**Inputs:**

| Input | Source |
| --- | --- |
| NMEA bytes | `ByteStream` |
| `now` | caller |

**Outputs:**

| Output | Consumer |
| --- | --- |
| GPS fix `{lat, lon, alt, utc, age}`, or none | [telemetry](telemetry.md) |

## Invariants

- A fix is reported only while it is no older than the stale timeout; otherwise there is
  none, and no position or UTC either.
- All values of a fix are from the same second: RMC gives the position, date, and time,
  GGA the altitude, and they pair only when their times of day match.
- A sentence that reports no fix does not clear the last one; only age does. The
  telescope does not move, so a dropout shorter than the timeout is harmless.
- A receiver that repeats the same second does not refresh the fix.
- A step reads at most a bounded number of bytes, so it never runs long.
- Sentences with a missing or wrong checksum, or a value out of range, are dropped; they
  never change the fix. Bytes lost on the UART cost only the sentence they were in.

## Variation points

- **Receiver:** another GPS module that speaks NMEA needs no change; a binary protocol
  (UBX) replaces the parser.

## Methodology

- Small hand-written parser for the two sentences used, rather than TinyGPSPlus: that
  library reads its own clock, so the fix age could not be tested with a scripted `now`.
- Only measured fixes count: RMC status `A`, and GGA quality 1–5 (not estimated,
  manual, or simulated).

## Testing

**Unit:** the parser against literal sentences (signs, dates, ranges, checksums, lost
bytes), and the component through the `ByteStream` fake in chunks of different sizes
(sentences split across reads): fix acquired, fix lost, no fix, bad checksum, noise,
stale fix after the timeout.

**SIL only:** scripted NMEA from the simulator scenario reaching the ground station
(no-fix case included).

**Bench only:** UART wiring and real-sky reception, on the
[control bench](../../../telescope/bench/control/README.md).
