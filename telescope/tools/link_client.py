#!/usr/bin/env python3
"""Test client for the telescope's command link (TCP 8000) and telemetry (UDP 8001).

Join the telescope's Wi-Fi first. Runs protocol checks against the telescope and exits
non-zero on the first failure. --motion adds ManualMove and trajectory checks, which need
the control bench (a firmware whose axes are healthy). --telemetry SECONDS watches the
telemetry stream; under WSL's NAT networking it must run on Windows, because datagrams do not
reach WSL.

The config options (--config-reset, --config-set, --save, --config-get) replace the checks:
the client sends Hello, then runs those given in that order, prints one line per response,
and exits 1 on the first rejection. Paths name Config fields, such as az.pid.kp.
"""

import argparse
import importlib
import importlib.util
import math
import shutil
import socket
import subprocess
import sys
import tempfile
import time
from datetime import datetime, timezone
from pathlib import Path

from google.protobuf.descriptor import FieldDescriptor
from google.protobuf.internal.decoder import _DecodeVarint32
from google.protobuf.internal.encoder import _VarintBytes

PROTO_DIR = Path(__file__).resolve().parents[2] / "proto"
TELEMETRY_PORT = 8001
TELEMETRY_RATE_HZ = 20


class CheckFailed(Exception):
    """A check did not hold."""


def generate_protocol(out_dir):
    """Generate and import starfinder's command_pb2, telemetry_pb2, and config_pb2 from proto/."""
    protoc = shutil.which("protoc")
    if protoc is not None:
        compiler = [protoc]
    elif importlib.util.find_spec("grpc_tools") is not None:
        compiler = [sys.executable, "-m", "grpc_tools.protoc"]
    else:
        raise SystemExit("protoc not found; install the protobuf compiler, or grpcio-tools with pip")
    # protoc cannot read a UNC path (on Windows, running straight from \\wsl.localhost\...), so
    # compile local copies.
    names = ["config.proto", "command.proto", "telemetry.proto"]
    for name in names:
        shutil.copy(PROTO_DIR / name, Path(out_dir) / name)
    subprocess.run(
        [*compiler, f"--proto_path={out_dir}", f"--python_out={out_dir}", *names],
        check=True,
    )
    sys.path.insert(0, out_dir)
    return (importlib.import_module("command_pb2"), importlib.import_module("telemetry_pb2"),
            importlib.import_module("config_pb2"))


class Link:
    """One command connection: length-prefixed Request/Response messages."""

    def __init__(self, pb, host, port):
        self.pb = pb
        self.sock = socket.create_connection((host, port), timeout=5)
        self.buf = b""

    def close(self):
        self.sock.close()

    def call(self, request):
        """Send a Request and return the Response."""
        payload = request.SerializeToString()
        self.sock.sendall(_VarintBytes(len(payload)) + payload)
        while True:
            try:
                length, pos = _DecodeVarint32(self.buf, 0)
            except IndexError:
                length = None
            if length is not None and len(self.buf) >= pos + length:
                response = self.pb.Response()
                response.ParseFromString(self.buf[pos : pos + length])
                self.buf = self.buf[pos + length :]
                return response
            chunk = self.sock.recv(4096)
            if not chunk:
                raise CheckFailed("telescope closed the connection")
            self.buf += chunk


def expect(condition, message):
    if not condition:
        raise CheckFailed(message)
    print(f"ok: {message}")


def reason_name(pb, response):
    if response.WhichOneof("result") != "rejected":
        return "not rejected"
    return pb.RejectReason.Name(response.rejected.reason)


def expect_rejected(pb, response, name, what):
    got = reason_name(pb, response)
    if name:
        expect(got == name, f"{what}: rejected {name} (got {got})")
    else:
        expect(got != "not rejected", f"{what}: rejected ({got})")


def expect_accepted(response, what, pb=None):
    kind = response.WhichOneof("result")
    detail = ""
    if kind == "rejected" and pb is not None:
        detail = f" ({reason_name(pb, response)})"
    expect(kind == "accepted", f"{what}: accepted{detail}")


def request(pb, **kwargs):
    req = pb.Request()
    for name, value in kwargs.items():
        getattr(req, name).CopyFrom(value)
    return req


def protocol_checks(pb, host, port):
    link = Link(pb, host, port)
    try:
        r = link.call(request(pb, ping=pb.Ping()))
        expect_rejected(pb, r, "REJECT_REASON_HELLO_FIRST", "Ping before Hello")

        r = link.call(request(pb, hello=pb.Hello(protocol_version=1)))
        expect(r.WhichOneof("result") == "hello", "Hello: reply")
        expect(r.hello.protocol_version == 1, "Hello: protocol_version == 1")
        print(f"    firmware {r.hello.firmware_version}")

        r1 = link.call(request(pb, ping=pb.Ping()))
        expect_accepted(r1, "Ping", pb)
        time.sleep(0.2)
        r2 = link.call(request(pb, ping=pb.Ping()))
        expect_accepted(r2, "Ping", pb)
        expect(
            r2.telescope_time_us > r1.telescope_time_us,
            "telescope time increases between Pings",
        )

        r = link.call(request(pb, trajectory_start=pb.TrajectoryStart()))
        expect_rejected(pb, r, None, "TrajectoryStart with no trajectory")
    finally:
        link.close()

    link = Link(pb, host, port)
    try:
        r = link.call(request(pb, ping=pb.Ping()))
        expect_rejected(pb, r, "REJECT_REASON_HELLO_FIRST", "Ping on a new connection")
    finally:
        link.close()


def motion_checks(pb, host, port):
    link = Link(pb, host, port)
    try:
        hello = link.call(request(pb, hello=pb.Hello(protocol_version=1)))
        expect(hello.WhichOneof("result") == "hello",
               f"Hello: expected a hello reply, got {hello.WhichOneof('result')}")

        move = pb.ManualMove()
        move.rate.az_deg_s = 20.0
        expect_accepted(link.call(request(pb, manual_move=move)), "ManualMove rate az 20", pb)
        time.sleep(2)
        move = pb.ManualMove()
        move.stop.SetInParent()
        expect_accepted(link.call(request(pb, manual_move=move)), "ManualMove stop", pb)

        ping = link.call(request(pb, ping=pb.Ping()))
        start_us = ping.telescope_time_us + 2_000_000
        append = pb.TrajectoryAppend(trajectory_id=1)
        for i in range(5):
            append.points.add(t_us=start_us + i * 1_000_000, az_deg=5.0 * i, el_deg=0.0)
        expect_accepted(link.call(request(pb, trajectory_append=append)), "TrajectoryAppend", pb)
        expect_accepted(
            link.call(request(pb, trajectory_start=pb.TrajectoryStart())), "TrajectoryStart", pb
        )

        move = pb.ManualMove()
        move.go_to.az_deg = 10.0
        r = link.call(request(pb, manual_move=move))
        expect_rejected(pb, r, "REJECT_REASON_ABORT_TRAJECTORY_FIRST", "ManualMove go-to during trajectory")

        time.sleep(8)
        expect_accepted(
            link.call(request(pb, trajectory_abort=pb.TrajectoryAbort())),
            "TrajectoryAbort after the trajectory ended",
            pb,
        )
    finally:
        link.close()


def magnitude(message, field):
    """The length of a vector field, or nan when it is absent."""
    if not message.HasField(field):
        return math.nan
    vector = getattr(message, field)
    return math.hypot(vector.x, vector.y, vector.z)


def gps_text(message):
    """The GPS fix as text, or "none"."""
    if not message.HasField("gps"):
        return "none"
    fix = message.gps
    utc = datetime.fromtimestamp(fix.utc_unix_ms / 1000, timezone.utc)
    return (f"{fix.lat_deg:.6f},{fix.lon_deg:.6f} alt={fix.alt_m:.1f}m "
            f"utc={utc.isoformat(timespec='milliseconds')} age={fix.age_us / 1e6:.1f}s")


def telemetry_line(tpb, message):
    """One message as a line of text."""
    fault = "none"
    if message.HasField("fault"):
        fault = (f"{tpb.FaultReason.Kind.Name(message.fault.kind)}"
                 f"/{tpb.Axis.Name(message.fault.axis)}")
    return (f"t={message.telescope_time_us / 1e6:.2f}s {tpb.Mode.Name(message.mode)} fault={fault} "
            f"az={message.az.angle_deg:.1f} el={message.el.angle_deg:.1f} "
            f"focus={message.focus.angle_deg:.1f} tube_el={message.imu.tube_elevation_deg:.1f} "
            f"|accel|={magnitude(message.imu, 'accel_g'):.2f}g "
            f"|mag|={magnitude(message.imu, 'mag_ut'):.1f}uT "
            f"heap={message.system.free_heap_bytes} drops={message.system.link.udp_drops} "
            f"overruns={message.system.tick_overruns} gps={gps_text(message)}")


def set_rate(pb, link, rate_hz):
    return link.call(request(pb, set_telemetry_rate=pb.SetTelemetryRate(rate_hz=rate_hz)))


def collect_telemetry(pb, tpb, link, udp, seconds):
    """Receive for a time, pinging once a second; return the messages and their senders."""
    # Drop what arrived before the rate was set, so only the new rate is counted.
    udp.setblocking(False)
    try:
        while True:
            udp.recvfrom(2048)
    except BlockingIOError:
        pass
    udp.settimeout(0.1)

    messages = []
    senders = set()
    start = time.monotonic()
    next_second = start + 1
    while (now := time.monotonic()) < start + seconds:
        if now >= next_second:
            next_second += 1
            if messages:
                print(telemetry_line(tpb, messages[-1]))
            link.call(request(pb, ping=pb.Ping()))
        try:
            data, sender = udp.recvfrom(2048)
        except TimeoutError:
            continue
        messages.append(tpb.Telemetry.FromString(data))
        senders.add(sender[0])
    return messages, senders


def telemetry_checks(pb, tpb, host, port, seconds):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
        udp.bind(("0.0.0.0", TELEMETRY_PORT))
        link = Link(pb, host, port)
        try:
            hello = link.call(request(pb, hello=pb.Hello(protocol_version=1)))
            expect(hello.WhichOneof("result") == "hello", "Hello: reply")

            r = set_rate(pb, link, 0)
            expect_rejected(pb, r, "REJECT_REASON_INVALID", "SetTelemetryRate 0")
            expect(r.rejected.detail == "rate_hz", "SetTelemetryRate 0: names rate_hz")
            expect_accepted(
                set_rate(pb, link, TELEMETRY_RATE_HZ), f"SetTelemetryRate {TELEMETRY_RATE_HZ}", pb
            )

            messages, senders = collect_telemetry(pb, tpb, link, udp, seconds)
        finally:
            link.close()

    wanted = TELEMETRY_RATE_HZ * seconds
    expect(
        0.9 * wanted <= len(messages) <= 1.1 * wanted,
        f"{len(messages)} datagrams in {seconds:g} s (wanted {wanted:g} +/- 10 %)",
    )
    expect(senders == {socket.gethostbyname(host)}, f"datagrams come from {host} (got {senders})")
    times = [message.telescope_time_us for message in messages]
    expect(all(a < b for a, b in zip(times, times[1:])), "telemetry times strictly increase")
    expect(
        all(message.mode != tpb.MODE_UNSPECIFIED for message in messages), "the mode is always set"
    )
    overruns = [message.system.tick_overruns for message in messages]
    expect(overruns[0] == overruns[-1], f"no new tick overruns ({overruns[0]} to {overruns[-1]})")


class ConfigError(Exception):
    """A --config-set argument names no field or carries a bad value."""


def parse_value(field, path, text):
    """Convert a command-line value to a scalar field's type."""
    try:
        if field.cpp_type == FieldDescriptor.CPPTYPE_BOOL:
            if text not in ("true", "false"):
                raise ValueError(text)
            return text == "true"
        if field.cpp_type in (FieldDescriptor.CPPTYPE_DOUBLE, FieldDescriptor.CPPTYPE_FLOAT):
            return float(text)
        value = int(text, 0)
        if field.cpp_type in (FieldDescriptor.CPPTYPE_UINT32, FieldDescriptor.CPPTYPE_UINT64) \
                and value < 0:
            raise ValueError(text)
        return value
    except ValueError:
        raise ConfigError(f"bad value for {path}: {text}") from None


def config_changes(cpb, pairs):
    """A partial Config from PATH=VALUE strings; raises ConfigError on a bad one."""
    config = cpb.Config()
    for pair in pairs:
        path, sep, text = pair.partition("=")
        if not sep:
            raise ConfigError(f"expected PATH=VALUE, got {pair}")
        message = config
        parts = path.split(".")
        for i, part in enumerate(parts):
            field = message.DESCRIPTOR.fields_by_name.get(part)
            leaf = i == len(parts) - 1
            if field is None or leaf != (field.message_type is None):
                raise ConfigError(f"unknown field {path}")
            if not leaf:
                message = getattr(message, part)
        try:
            setattr(message, parts[-1], parse_value(field, path, text))
        except ValueError:  # out of the field's integer range
            raise ConfigError(f"bad value for {path}: {text}") from None
    return config


def config_lines(message, prefix=""):
    """One path=value line per field present, sorted by path."""
    lines = []
    for field, value in message.ListFields():
        path = f"{prefix}{field.name}"
        if field.message_type is not None:
            lines.extend(config_lines(value, f"{path}."))
        elif field.cpp_type == FieldDescriptor.CPPTYPE_BOOL:
            lines.append(f"{path}={'true' if value else 'false'}")
        elif field.cpp_type in (FieldDescriptor.CPPTYPE_DOUBLE, FieldDescriptor.CPPTYPE_FLOAT):
            lines.append(f"{path}={value:.9g}")
        else:
            lines.append(f"{path}={value}")
    return sorted(lines)


def report(pb, what, response, expected):
    """Print one response line; return False if it was a rejection."""
    kind = response.WhichOneof("result")
    if kind == "rejected":
        detail = f" {response.rejected.detail}" if response.rejected.detail else ""
        print(f"{what}: rejected {reason_name(pb, response)}{detail}")
        return False
    if kind != expected:
        raise CheckFailed(f"{what}: unexpected reply {kind}")
    note = ""
    if kind == "config_set" and response.config_set.reboot_required:
        note = ", reboot required"
    print(f"{what}: accepted{note}")
    return True


def config_commands(pb, host, port, args, changes):
    """Run the config options in order; return the exit status."""
    link = Link(pb, host, port)
    try:
        hello = link.call(request(pb, hello=pb.Hello(protocol_version=1)))
        if hello.WhichOneof("result") != "hello":
            raise CheckFailed(f"Hello: expected a hello reply, got {hello.WhichOneof('result')}")
        if args.config_reset:
            r = link.call(request(pb, config_reset=pb.ConfigReset()))
            if not report(pb, "reset", r, "config_set"):
                return 1
        if changes is not None:
            r = link.call(request(pb, config_set=pb.ConfigSet(config=changes)))
            if not report(pb, "set", r, "config_set"):
                return 1
        if args.save:
            r = link.call(request(pb, config_save=pb.ConfigSave()))
            if not report(pb, "save", r, "accepted"):
                return 1
        if args.config_get:
            r = link.call(request(pb, config_get=pb.ConfigGet()))
            if r.WhichOneof("result") != "config_get":
                report(pb, "get", r, "config_get")
                return 1
            for line in config_lines(r.config_get.config):
                print(line)
    finally:
        link.close()
    return 0


def positive_seconds(text):
    """An argparse type: a finite duration greater than zero."""
    seconds = float(text)
    if not (math.isfinite(seconds) and seconds > 0):
        raise argparse.ArgumentTypeError("must be greater than 0")
    return seconds


def main():
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument("--host", default="192.168.4.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument(
        "--motion", action="store_true", help="also check motion (control bench only)"
    )
    parser.add_argument(
        "--telemetry", type=positive_seconds, metavar="SECONDS",
        help="also watch the telemetry stream for this long",
    )
    parser.add_argument("--config-get", action="store_true", help="print every config value")
    parser.add_argument(
        "--config-set", nargs="+", metavar="PATH=VALUE",
        help="change config values in one ConfigSet (RAM only; add --save to keep them)",
    )
    parser.add_argument(
        "--config-reset", action="store_true", help="restore the default config (RAM only)"
    )
    parser.add_argument("--save", action="store_true", help="save the current config")
    args = parser.parse_args()
    config_mode = args.config_get or args.config_set or args.config_reset or args.save

    with tempfile.TemporaryDirectory() as tmp:
        pb, tpb, cpb = generate_protocol(tmp)
        if config_mode:
            try:
                changes = config_changes(cpb, args.config_set) if args.config_set else None
            except ConfigError as error:
                print(f"error: {error}", file=sys.stderr)
                return 2
            try:
                return config_commands(pb, args.host, args.port, args, changes)
            except CheckFailed as failure:
                print(f"FAIL: {failure}", file=sys.stderr)
                return 1
            except OSError as error:
                print(f"FAIL: cannot talk to {args.host}:{args.port}: {error}", file=sys.stderr)
                return 1
        try:
            protocol_checks(pb, args.host, args.port)
            if args.telemetry:
                telemetry_checks(pb, tpb, args.host, args.port, args.telemetry)
            if args.motion:
                motion_checks(pb, args.host, args.port)
        except CheckFailed as failure:
            print(f"FAIL: {failure}", file=sys.stderr)
            return 1
        except OSError as error:
            print(f"FAIL: cannot talk to {args.host}:{args.port}: {error}", file=sys.stderr)
            return 1
    print("all checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
