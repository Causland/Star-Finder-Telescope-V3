#!/usr/bin/env python3
"""Test client for the telescope's TCP command link (port 8000).

Join the telescope's Wi-Fi first. Runs protocol checks against the telescope and exits
non-zero on the first failure. --motion adds ManualMove and trajectory checks, which need
the control bench (a firmware whose axes are healthy).
"""

import argparse
import importlib
import shutil
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from google.protobuf.internal.decoder import _DecodeVarint32
from google.protobuf.internal.encoder import _VarintBytes

PROTO_DIR = Path(__file__).resolve().parents[2] / "proto"


class CheckFailed(Exception):
    """A check did not hold."""


def generate_protocol(out_dir):
    """Generate and import starfinder's command_pb2 from proto/command.proto."""
    protoc = shutil.which("protoc")
    if protoc is None:
        raise SystemExit("protoc not found; install the protobuf compiler")
    subprocess.run(
        [protoc, f"--proto_path={PROTO_DIR}", f"--python_out={out_dir}", "command.proto"],
        check=True,
    )
    sys.path.insert(0, out_dir)
    return importlib.import_module("command_pb2")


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
        r = link.call(request(pb, trajectory_abort=pb.TrajectoryAbort()))
        expect_rejected(pb, r, "REJECT_REASON_WRONG_MODE", "TrajectoryAbort after the trajectory ended")
    finally:
        link.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument("--host", default="192.168.4.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument(
        "--motion", action="store_true", help="also check motion (control bench only)"
    )
    args = parser.parse_args()

    with tempfile.TemporaryDirectory() as tmp:
        pb = generate_protocol(tmp)
        try:
            protocol_checks(pb, args.host, args.port)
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
