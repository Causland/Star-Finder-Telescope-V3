# Link

Part of the [application core](00-overview.md).

## Responsibility

Carries bytes between the telescope and the ground station
([04](../04-communication.md)) and judges whether the ground station is still there.
Four parts:

- **Framing** (pure): splits a TCP byte stream into length-prefixed protobuf messages
  and encodes outgoing ones. Shared by the command, capture, and OTA channels.
- **Link monitor** (pure): turns connection events and command arrival times into
  `LinkState`.
- **Socket shell** (thin): owns the listening and connected sockets, the UDP sender,
  and the learned ground station address. No decisions beyond "move bytes".
- **Network loop** (portable, `runtime`): one pass moves frames from the socket shell
  through framing to the [command dispatcher](command-dispatcher.md), sends the
  responses back, and steps the link monitor.

It does not interpret messages (the [command dispatcher](command-dispatcher.md)
does) or decide what link loss means (the [supervisor](safety-supervisor.md) does).

## Owned state

- Framing: partial-frame buffer per TCP connection.
- Link monitor: connection state, time of the last command received.
- Network loop: whether the current connection has sent `Hello`, and which connection
  sent the request in flight.
- Socket shell: sockets, ground station address (D23).

## Contract

**Framing:**

- `FrameDecoder<MaxPayload>`: a fixed buffer the socket shell reads into. `space()`
  gives the free bytes (compacting first), `commit(count)` marks bytes written, and
  `next()` returns the payload of the next complete frame, or none when only a partial
  one is buffered (kept for the next read). Error (`BAD_LENGTH`, `TOO_LARGE`) on a
  malformed length or a frame larger than the largest message of that channel.
- `decodeRequest(payload)` decodes a request frame (none if nanopb rejects it);
  `encodeResponse(response, out)` writes the response with its length prefix.

**Link monitor:** `step(now, events) → LinkState`, where events are `disconnected`,
`connected`, and `command_received`, applied in that order within a step (so a
replacement connection in one step stays connected). A connect counts as activity, so a
fresh client is `Connected` until the timeout. `connections()` returns how many
connections have been accepted.

| `LinkState` | Meaning |
| --- | --- |
| `Connected` | command client connected, last connect or command within the silence timeout |
| `Silent` | connected, but no command for longer than the timeout |
| `Disconnected` | no command client |

**Socket shell:**

- Accepts one command client. A new connection replaces the old one (the old one is
  closed and counts as a disconnect), so a ground station that restarts gets back in
  at once, without waiting for a half-open socket to time out.
- Learns the ground station address from the command connection and sends all UDP
  streams (telemetry, logs, live view) there. No client → UDP streams are not sent.
- The UDP sender (`runtime::UdpSender`) is one socket for every stream. The telemetry
  publisher (`runtime::TelemetryPublisher`) uses it to send each [telemetry](telemetry.md)
  message as one datagram, without a length prefix, to port 8001 (`TELEMETRY_PORT`) at the
  current command client's address. A replacement client takes the stream over.
- Never blocks the caller: reads and writes are non-blocking; a datagram that cannot be
  sent at once, whatever the reason, is dropped and counted.

**Network loop:** `step(now, results) → intent or none`, run repeatedly on one task;
`busy(now)` when the returned intent could not be handed to the control loop;
`snapshot()`. One pass, in order:

1. Complete each tick result through the dispatcher. Its response is sent only if the
   connection that sent the request is still the current one; after a drop or a
   replacement the response is discarded (the dispatcher is still completed, so the next
   connection's requests can be taken).
2. Accept a pending connection: it replaces the current one, and its frame buffer and
   Hello state start empty.
3. Send pending output.
4. While a client is connected, no output is pending, and no request is in flight, take
   the next frame (receiving more bytes when none is buffered). A frame error or a frame
   nanopb cannot decode closes the connection. Otherwise the dispatcher answers it at
   once (sent, then the next frame), or turns it into an intent, which ends the pass.
5. Step the link monitor with this pass's events.

- **Hello first:** every connection, including one that replaces another, must start with
  `Hello`. Anything else before it is answered `rejected{hello_first}` and the connection
  stays open; the refusal still counts as command activity. A later `Hello` is answered
  again. `Hello` does not reset telescope state.
- **One request in flight:** responses carry no request id and are matched by order, so
  no frame is taken while a request is in flight or a response is still being sent; TCP
  back-pressures the client.
- **At most `MAX_FRAMES_PER_PASS` (8) frames per pass:** a client that keeps sending
  cannot hold the task in one pass; the rest stay buffered for the next.
- **Silence timeout** from the config at boot (`network.link_silence_timeout_us`,
  3 s by default, several times the ground station's idle ping period; 1–10 s). The
  command port 8000 (`COMMAND_PORT`) is a constant.

**Inputs / outputs:**

| Direction | What | Peer |
| --- | --- | --- |
| In | request messages | [command dispatcher](command-dispatcher.md) |
| Out | response messages | from the dispatcher |
| Out | UDP datagrams | from [telemetry](telemetry.md), [log forwarder](log-forwarder.md), [camera service](camera-service.md) |
| Out | `LinkState` | [supervisor](safety-supervisor.md) (via [control loop](control-loop.md)), [OTA](ota.md) |

**Snapshot** (`core::LinkSnapshot_t`): `LinkState`, connection count, bytes in/out (TCP and
UDP together), UDP drops (datagrams that could not be sent). The network loop fills in its
TCP part; the telemetry publisher adds the UDP sender's bytes and drops.

## Invariants

- A frame error closes that connection; nothing partial is passed on.
- `LinkState` is `Connected` only while a connect or a command arrived within the
  timeout (a connect counts as activity). The
  ground station pings while idle so a healthy link never looks silent.
- The ground station address is only ever learned from an accepted command
  connection.

## Variation points

- **Transport.** Wi-Fi AP today. Another transport (e.g. station mode, USB serial)
  replaces the socket shell; framing and the monitor stay.
- **Framing format.** Protobuf length-delimited today; a change touches framing
  only.
- **Authentication.** None today (the Wi-Fi password is the trust boundary, D22). A
  handshake would sit between the socket shell and the dispatcher.

## Methodology

- Length prefix: protobuf varint (length-delimited encoding), as written by nanopb's
  `pb_encode_delimited` and prost's `encode_length_delimited`.
- Maximum frame size per channel comes from the nanopb `.options` bounds.

## Testing

**Unit:**

- framing: single message, many messages in one read, a message split byte by byte,
  oversize length, malformed varint;
- link monitor: each state change with scripted `now` and events, including a
  replacement connection;
- network loop (host, real sockets on `localhost`, real dispatcher): Hello-first per
  connection, queued requests answered with the tick's time, pipelined requests
  answered in order, `busy`, frame and decode errors closing the connection, a partial
  frame discarded on reconnect, a result for a replaced connection not sent, link state
  and counters;
- telemetry publisher (host, real sockets on `localhost`): a datagram reaches the connected
  client, nothing is due or sent without a client or before the first control tick, the
  stream follows a replacement client, a missing listener leaves the command link up, and
  bytes and drops are counted.

**SIL only:** the socket shell and network loop against the real ground station:
`ground-core` and `telescope-sim` on `localhost`, including link drop and reconnect
([06](../06-testing-and-simulation.md)).

**Bench only:** nothing in this component. Wi-Fi range and AP behavior are platform
concerns.
