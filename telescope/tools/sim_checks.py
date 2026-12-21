#!/usr/bin/env python3
"""End-to-end checks of telescope-sim over its real sockets.

Each check starts the simulator itself, in a fresh temporary directory with its own settings
file, on a free command port (--port 0) and on telemetry and truth ports this script binds. It
talks to the simulator through link_client.py and asserts on responses, on telemetry, on the
simulator's log lines (stdout), and on the truth channel (the simulated mount's ground truth).
Prints ok:/FAIL:/skip: lines and exits 1 if any check failed. See telescope/README.md.
"""

import argparse
import json
import math
import os
import re
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import link_client as lc  # noqa: E402

TELESCOPE_DIR = Path(__file__).resolve().parents[1]
DEFAULT_SIM = TELESCOPE_DIR / "build" / "host" / "sim" / "telescope-sim"

START_TIMEOUT_S = 10
# The simulator's compiled-in defaults that the checks rely on (host/sim/src/main.cpp).
HOLD_BAND_DEG = 3.0
LINK_SILENCE_TIMEOUT_S = 3.0
TRAJECTORY_SETTLE_TIMEOUT_S = 5.0
# Ping at least this often while waiting, so the link never looks silent.
KEEPALIVE_S = 1.0
# A true shaft speed below this counts as stopped, in °/s.
STOPPED_DPS = 0.5
AXES = ("az", "el", "focus")


class Receiver:
    """A UDP socket on 127.0.0.1 with a thread that keeps the latest decoded datagram."""

    def __init__(self, decode):
        self.decode = decode
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.1)
        self.port = self.sock.getsockname()[1]
        self.lock = threading.Lock()
        self.message = None
        self.count = 0
        self.closing = False
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        while not self.closing:
            try:
                data = self.sock.recv(65536)
            except (TimeoutError, socket.timeout):
                continue
            except OSError:
                return
            message = self.decode(data)
            with self.lock:
                self.message = message
                self.count += 1

    def latest(self):
        with self.lock:
            return self.message

    def clear(self):
        """Forget the latest message, so the next one read is newer than this call."""
        with self.lock:
            self.message = None

    def close(self):
        self.closing = True
        self.thread.join()
        self.sock.close()


class Sim:
    """One telescope-sim process, with its stdout lines collected by a thread."""

    def __init__(self, ctx):
        self.ctx = ctx
        self.lines = []
        self.lock = threading.Condition()
        self.process = subprocess.Popen(
            [str(ctx.sim_path), "--settings", str(ctx.settings), "--port", "0",
             "--telemetry-port", str(ctx.telemetry.port), "--truth-port", str(ctx.truth.port)],
            stdout=subprocess.PIPE, text=True, cwd=ctx.dir,
        )
        self.reader = threading.Thread(target=self.read, daemon=True)
        self.reader.start()
        match = self.wait_line(r"listening on port (\d+)", START_TIMEOUT_S)
        if match is None:
            self.stop()
            raise lc.CheckFailed(f"telescope-sim did not start; it printed {self.lines}")
        self.port = int(match.group(1))

    def read(self):
        for line in self.process.stdout:
            with self.lock:
                self.lines.append(line.rstrip("\n"))
                self.lock.notify_all()

    def wait_line(self, pattern, timeout, start=0):
        """Wait for a line from index `start` on matching `pattern`; return the match or None."""
        regex = re.compile(pattern)
        deadline = time.monotonic() + timeout
        with self.lock:
            while True:
                for line in self.lines[start:]:
                    if match := regex.fullmatch(line):
                        return match
                remaining = deadline - time.monotonic()
                if remaining <= 0 or self.process.poll() is not None:
                    return None
                self.lock.wait(min(remaining, 0.1))

    def line_count(self):
        with self.lock:
            return len(self.lines)

    def modes(self, start=0):
        """The modes the simulator logged from line `start` on, in order."""
        with self.lock:
            return [line.split()[1] for line in self.lines[start:] if line.startswith("mode ")]

    def connect(self):
        """Open a command connection and say Hello."""
        link = lc.Link(self.ctx.pb, "127.0.0.1", self.port)
        hello = link.call(lc.request(self.ctx.pb, hello=self.ctx.pb.Hello(protocol_version=1)))
        if hello.WhichOneof("result") != "hello":
            link.close()
            raise lc.CheckFailed(f"Hello: expected a hello reply, got {hello.WhichOneof('result')}")
        return link

    def stop(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGTERM)
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        self.reader.join(timeout=1)
        code = self.process.returncode
        if code != 0:
            raise lc.CheckFailed(f"telescope-sim exited with status {code}")


class Context:
    """What one check works with: a temp dir and settings file, the receivers, and the sims."""

    def __init__(self, sim_path, pb, tpb, cpb):
        self.sim_path = sim_path
        self.pb, self.tpb, self.cpb = pb, tpb, cpb
        self.tmp = tempfile.TemporaryDirectory(prefix="sim-check-")
        self.dir = Path(self.tmp.name)
        self.settings = self.dir / "settings.bin"
        self.telemetry = Receiver(tpb.Telemetry.FromString)
        self.truth = Receiver(lambda data: json.loads(data))
        self.sims = []

    def start(self):
        """Start a simulator on this check's settings file."""
        self.telemetry.clear()
        self.truth.clear()
        sim = Sim(self)
        self.sims.append(sim)
        return sim

    def close(self):
        errors = []
        for sim in self.sims:
            try:
                sim.stop()
            except lc.CheckFailed as error:
                errors.append(str(error))
        self.telemetry.close()
        self.truth.close()
        self.tmp.cleanup()
        if errors:
            raise lc.CheckFailed("; ".join(errors))


# Helpers


def ping(ctx, link):
    return link.call(lc.request(ctx.pb, ping=ctx.pb.Ping()))


def wait_for(ctx, link, what, predicate, timeout):
    """Poll `predicate` until it returns a true value, pinging `link` (if any) to keep it alive.

    Returns that value; raises CheckFailed after `timeout` seconds.
    """
    deadline = time.monotonic() + timeout
    next_ping = time.monotonic() + KEEPALIVE_S
    while True:
        value = predicate()
        if value:
            return value
        now = time.monotonic()
        if now >= deadline:
            raise lc.CheckFailed(f"timed out after {timeout:g} s waiting for {what}")
        if link is not None and now >= next_ping:
            ping(ctx, link)
            next_ping = now + KEEPALIVE_S
        time.sleep(0.02)


def telemetry(ctx, link):
    """The next telemetry message (newer than this call)."""
    ctx.telemetry.clear()
    return wait_for(ctx, link, "telemetry", ctx.telemetry.latest, 3)


def truth(ctx, link=None):
    """The next truth datagram (newer than this call)."""
    ctx.truth.clear()
    return wait_for(ctx, link, "the truth channel", ctx.truth.latest, 3)


def mode_name(ctx, message):
    return ctx.tpb.Mode.Name(message.mode)


def config_get(ctx, link):
    r = link.call(lc.request(ctx.pb, config_get=ctx.pb.ConfigGet()))
    if r.WhichOneof("result") != "config_get":
        raise lc.CheckFailed(f"ConfigGet: expected a config_get reply, got {r.WhichOneof('result')}")
    return r.config_get.config


def config_set(ctx, link, *pairs):
    changes = lc.config_changes(ctx.cpb, pairs)
    return link.call(lc.request(ctx.pb, config_set=ctx.pb.ConfigSet(config=changes)))


def config_value(config, path):
    message = config
    for part in path.split("."):
        message = getattr(message, part)
    return message


def manual_move(ctx, link, **kind):
    """Send a ManualMove: rate=(az, el), go_to=(az, el), or stop=True."""
    move = ctx.pb.ManualMove()
    if "rate" in kind:
        move.rate.az_deg_s, move.rate.el_deg_s = kind["rate"]
    elif "go_to" in kind:
        move.go_to.az_deg, move.go_to.el_deg = kind["go_to"]
    else:
        move.stop.SetInParent()
    return link.call(lc.request(ctx.pb, manual_move=move))


def offsets(ctx, link):
    """Per axis, the true axis angle minus the angle the telescope measures.

    The telescope measures each axis from where it was at boot (no absolute reference yet), so
    the true angle of a telescope target is the target plus this offset. Read while the axes are
    still.
    """
    message = telemetry(ctx, link)
    true = truth(ctx, link)
    return {axis: true[axis]["axis_deg"] - getattr(message, axis).angle_deg for axis in AXES}


def stopped(true, axes=("az", "el")):
    return all(abs(true[axis]["shaft_speed_dps"]) < STOPPED_DPS for axis in axes)


def unpowered(true, axes=("az", "el")):
    return all(true[axis]["pulse_us"] is None for axis in axes)


# Checks


def check_config_round_trip(ctx):
    sim = ctx.start()
    link = sim.connect()
    r = config_set(ctx, link, "az.pid.kp=0.02", "network.telemetry_rate_hz=5")
    lc.expect(r.WhichOneof("result") == "config_set",
              f"ConfigSet az.pid.kp=0.02 network.telemetry_rate_hz=5: applied "
              f"(got {r.WhichOneof('result')}, {lc.reason_name(ctx.pb, r)})")
    lc.expect(r.config_set.reboot_required,
              "ConfigSet reports a reboot is required (the telemetry rate applies at boot)")
    config = config_get(ctx, link)
    lc.expect(math.isclose(config_value(config, "az.pid.kp"), 0.02),
              f"ConfigGet reflects az.pid.kp=0.02 (got {config_value(config, 'az.pid.kp'):g})")
    lc.expect(math.isclose(config_value(config, "el.pid.kp"), 0.01),
              f"ConfigGet leaves el.pid.kp at 0.01 (got {config_value(config, 'el.pid.kp'):g})")
    lc.expect(telemetry(ctx, link).system.config_unsaved, "telemetry reports unsaved changes")
    lc.expect_accepted(link.call(lc.request(ctx.pb, config_save=ctx.pb.ConfigSave())),
                       "ConfigSave", ctx.pb)
    lc.expect(not telemetry(ctx, link).system.config_unsaved,
              "telemetry reports no unsaved changes after ConfigSave")
    before = lc.config_lines(config)
    link.close()
    sim.stop()

    sim = ctx.start()
    lc.expect(sim.wait_line(r"config: STORED", 1) is not None,
              "after a restart the simulator logs config: STORED")
    link = sim.connect()
    config = config_get(ctx, link)
    lc.expect(math.isclose(config_value(config, "az.pid.kp"), 0.02),
              f"after a restart ConfigGet still reflects az.pid.kp=0.02 "
              f"(got {config_value(config, 'az.pid.kp'):g})")
    lc.expect(lc.config_lines(config) == before, "after a restart the whole config is unchanged")
    source = telemetry(ctx, link).system.config_source
    lc.expect(source == ctx.tpb.SystemState.CONFIG_SOURCE_STORED,
              f"telemetry config source STORED (got {ctx.tpb.SystemState.ConfigSource.Name(source)})")
    first = ctx.telemetry.count
    time.sleep(2)
    rate_hz = (ctx.telemetry.count - first) / 2
    lc.expect(4 <= rate_hz <= 6, f"after a restart telemetry comes at the saved 5 Hz ({rate_hz:g} Hz)")
    link.close()


def boot_on_defaults(ctx, expected_log):
    """Start a sim, check it logs `expected_log` and reports defaults; return its ConfigGet."""
    sim = ctx.start()
    match = sim.wait_line(r"config: .*", 1)
    lc.expect(match is not None and match.group(0) == expected_log,
              f"the simulator logs '{expected_log}' (got '{match.group(0) if match else None}')")
    link = sim.connect()
    message = telemetry(ctx, link)
    source = message.system.config_source
    lc.expect(source == ctx.tpb.SystemState.CONFIG_SOURCE_DEFAULTS,
              f"telemetry config source DEFAULTS (got {ctx.tpb.SystemState.ConfigSource.Name(source)})")
    lc.expect(not message.system.config_unsaved, "telemetry reports no unsaved changes")
    config = config_get(ctx, link)
    link.close()
    sim.stop()
    return config


def check_corrupt_config(ctx):
    defaults = boot_on_defaults(ctx, "config: NOTHING_STORED")
    lc.expect(not ctx.settings.exists(), "booting on defaults writes no settings file")
    garbage = bytes(range(256)) * 2
    ctx.settings.write_bytes(garbage)
    config = boot_on_defaults(ctx, "config: UNREADABLE")
    lc.expect(lc.config_lines(config) == lc.config_lines(defaults),
              "with a corrupt settings file ConfigGet gives the defaults")
    lc.expect(ctx.settings.read_bytes() == garbage,
              "the corrupt settings file is left as it was until a ConfigSave")


def check_config_bounds(ctx):
    sim = ctx.start()
    link = sim.connect()
    before = lc.config_lines(config_get(ctx, link))
    r = config_set(ctx, link, "az.pid.kp=5")
    lc.expect_rejected(ctx.pb, r, "REJECT_REASON_CONFIG_INVALID", "ConfigSet az.pid.kp=5 (max 1)")
    lc.expect(r.rejected.detail == "az.pid.kp",
              f"the rejection names az.pid.kp (got '{r.rejected.detail}')")
    r = config_set(ctx, link, "el.pid.kp=0.05", "az.pid.kp=5")
    lc.expect_rejected(ctx.pb, r, "REJECT_REASON_CONFIG_INVALID",
                       "ConfigSet of a valid and an out-of-bounds field")
    lc.expect(lc.config_lines(config_get(ctx, link)) == before,
              "after the rejections ConfigGet is unchanged (the valid field was not applied)")
    lc.expect(not telemetry(ctx, link).system.config_unsaved, "telemetry reports no unsaved changes")
    link.close()


def go_to_and_check(ctx, link, offset, target):
    """Go to an az/el target; check the truth gets there and the axes stop."""
    lc.expect_accepted(manual_move(ctx, link, go_to=target),
                       f"ManualMove go-to az={target[0]:g} el={target[1]:g}", ctx.pb)
    want = {"az": target[0] + offset["az"], "el": target[1] + offset["el"]}

    def holding(message):
        return message.az.HasField("setpoint_deg") or message.el.HasField("setpoint_deg")

    # The go-to holds its target (a setpoint in telemetry) until both axes settle, then drops it.
    ctx.telemetry.clear()
    wait_for(ctx, link, "the go-to to start",
             lambda: (m := ctx.telemetry.latest()) and holding(m), 2)

    def arrived():
        true = ctx.truth.latest()
        message = ctx.telemetry.latest()
        if true is None or message is None or holding(message):
            return None
        return stopped(true) and unpowered(true) and true

    true = wait_for(ctx, link, "the go-to to settle", arrived, 30)
    errors = {axis: true[axis]["axis_deg"] - want[axis] for axis in ("az", "el")}
    for axis in ("az", "el"):
        lc.expect(abs(errors[axis]) <= HOLD_BAND_DEG,
                  f"true {axis} reaches its target within the {HOLD_BAND_DEG:g}° hold band "
                  f"(true error {errors[axis]:+.2f}°)")
    lc.expect(stopped(true) and unpowered(true), "the az and el servos are stopped and unpowered")
    return true


def check_manual_go_to(ctx):
    sim = ctx.start()
    link = sim.connect()
    offset = offsets(ctx, link)
    print(f"    true minus measured at boot: az {offset['az']:+.2f}° el {offset['el']:+.2f}°")
    go_to_and_check(ctx, link, offset, (30.0, 0.0))
    go_to_and_check(ctx, link, offset, (30.0, 20.0))
    go_to_and_check(ctx, link, offset, (-15.0, 5.0))
    # A settled go-to stops the outputs but stays in Manual (safety-supervisor.md, transition
    # table); ManualMove stop returns to Hold.
    mode = mode_name(ctx, telemetry(ctx, link))
    lc.expect(mode == "MODE_MANUAL", f"after a settled go-to the mode stays MANUAL (got {mode})")
    lc.expect_accepted(manual_move(ctx, link, stop=True), "ManualMove stop", ctx.pb)
    message = wait_for(ctx, link, "MODE_HOLD in telemetry",
                       lambda: (m := ctx.telemetry.latest()) and m.mode == ctx.tpb.MODE_HOLD and m,
                       2)
    lc.expect(message.mode == ctx.tpb.MODE_HOLD, "after ManualMove stop the mode is HOLD")
    link.close()


def start_rate_move(ctx, link, rate):
    lc.expect_accepted(manual_move(ctx, link, rate=rate),
                       f"ManualMove rate az={rate[0]:g} el={rate[1]:g} °/s", ctx.pb)
    wait_for(ctx, link, "true az to move",
             lambda: (t := ctx.truth.latest()) and abs(t["az"]["shaft_speed_dps"]) >= STOPPED_DPS, 3)
    time.sleep(1)  # keep moving for a while
    start = truth(ctx, link)
    lc.expect(start["az"]["pulse_us"] is not None, "the az servo is driven during the rate move")


def expect_hold_after_link_loss(ctx, sim, first_line, lost_at, within_s):
    """Check the axes stop at once and the simulator logs Hold within `within_s` of `lost_at`."""
    true = wait_for(ctx, None, "true az/el to stop and lose power",
                    lambda: (t := ctx.truth.latest()) and stopped(t) and unpowered(t) and t,
                    within_s + 1)
    elapsed = time.monotonic() - lost_at
    lc.expect(elapsed <= within_s, f"the axes stop and lose power {elapsed:.2f} s after the loss")
    lc.expect(sim.wait_line(r"mode hold", 0.5, first_line) is not None,
              f"the simulator logs mode hold (logged {sim.modes(first_line)})")
    time.sleep(1)
    later = truth(ctx)
    drift = abs(later["az"]["axis_deg"] - true["az"]["axis_deg"])
    lc.expect(drift < 0.1 and stopped(later), f"the axes stay put afterwards (az moved {drift:.3f}°)")
    # Telemetry only flows to a connected client: reconnect to see the mode it reports.
    link = sim.connect()
    mode = mode_name(ctx, telemetry(ctx, link))
    lc.expect(mode == "MODE_HOLD", f"a new connection sees MODE_HOLD in telemetry (got {mode})")
    link.close()


def check_link_drop_manual(ctx):
    sim = ctx.start()
    link = sim.connect()
    start_rate_move(ctx, link, (10.0, 0.0))
    first_line = sim.line_count()
    link.close()
    lost_at = time.monotonic()
    print("    closed the connection during the rate move")
    # A closed connection is Disconnected at the network thread's next pass: Manual ends then.
    expect_hold_after_link_loss(ctx, sim, first_line, lost_at, 0.5)


def check_link_silence_manual(ctx):
    sim = ctx.start()
    link = sim.connect()
    start_rate_move(ctx, link, (10.0, 0.0))
    ping(ctx, link)  # the last command: the silence starts here
    silent_from = time.monotonic()
    first_line = sim.line_count()
    print(f"    stopped sending, connection open ({LINK_SILENCE_TIMEOUT_S:g} s silence timeout)")
    wait_for(ctx, None, "true az/el to stop and lose power",
             lambda: (t := ctx.truth.latest()) and stopped(t) and unpowered(t),
             LINK_SILENCE_TIMEOUT_S + 2)
    elapsed = time.monotonic() - silent_from
    lc.expect(LINK_SILENCE_TIMEOUT_S - 0.3 <= elapsed <= LINK_SILENCE_TIMEOUT_S + 0.5,
              f"the axes stop after the silence timeout ({elapsed:.2f} s of silence)")
    lc.expect(sim.wait_line(r"mode hold", 0.5, first_line) is not None,
              f"the simulator logs mode hold (logged {sim.modes(first_line)})")
    link.close()


def check_link_drop_trajectory(ctx):
    sim = ctx.start()
    link = sim.connect()
    offset = offsets(ctx, link)
    message = telemetry(ctx, link)
    az0, el0 = message.az.angle_deg, message.el.angle_deg
    now_us = ping(ctx, link).telescope_time_us
    start_us = now_us + 1_000_000
    step_s, count, step_deg = 1.0, 5, 5.0
    append = ctx.pb.TrajectoryAppend(trajectory_id=7)
    for i in range(count):
        append.points.add(t_us=start_us + int(i * step_s * 1e6), az_deg=az0 + step_deg * i,
                          el_deg=el0)
    final_az = az0 + step_deg * (count - 1)
    lc.expect_accepted(link.call(lc.request(ctx.pb, trajectory_append=append)),
                       f"TrajectoryAppend of {count} points, az {az0:.1f}° to {final_az:.1f}°",
                       ctx.pb)
    first_line = sim.line_count()
    lc.expect_accepted(link.call(lc.request(ctx.pb, trajectory_start=ctx.pb.TrajectoryStart())),
                       "TrajectoryStart", ctx.pb)
    wait_for(ctx, link, "true az to move",
             lambda: (t := ctx.truth.latest()) and abs(t["az"]["shaft_speed_dps"]) >= STOPPED_DPS,
             3)
    link.close()
    dropped_at_us = truth(ctx)["t_us"]
    print(f"    closed the connection {(dropped_at_us - start_us) / 1e6:.1f} s into the trajectory")
    lc.expect("hold" not in sim.modes(first_line), "the link drop does not end the trajectory")

    last_point_us = start_us + int((count - 1) * step_s * 1e6)
    match = sim.wait_line(r"mode hold", (last_point_us - dropped_at_us) / 1e6
                          + TRAJECTORY_SETTLE_TIMEOUT_S + 2, first_line)
    lc.expect(match is not None, f"the trajectory ends in Hold (logged {sim.modes(first_line)})")
    true = truth(ctx)
    lc.expect(true["t_us"] >= last_point_us,
              f"Hold comes after the last point ({(true['t_us'] - last_point_us) / 1e6:+.2f} s)")
    error = true["az"]["axis_deg"] - (final_az + offset["az"])
    lc.expect(abs(error) <= HOLD_BAND_DEG,
              f"true az finishes the buffer within the {HOLD_BAND_DEG:g}° hold band "
              f"(true error {error:+.2f}°)")
    true = wait_for(ctx, None, "true az/el to stop",
                    lambda: (t := ctx.truth.latest()) and stopped(t) and unpowered(t) and t, 1)
    lc.expect(stopped(true) and unpowered(true), "the az and el servos are stopped and unpowered")
    link = sim.connect()
    mode = mode_name(ctx, telemetry(ctx, link))
    lc.expect(mode == "MODE_HOLD", f"a new connection sees MODE_HOLD in telemetry (got {mode})")
    link.close()


def skip(reason):
    def check(ctx):
        raise Skipped(reason)
    return check


class Skipped(Exception):
    """A check that needs a simulator feature not built yet."""


CHECKS = {
    "config-round-trip": check_config_round_trip,
    "corrupt-config": check_corrupt_config,
    "config-bounds": check_config_bounds,
    "manual-go-to": check_manual_go_to,
    "link-drop-manual": check_link_drop_manual,
    "link-silence-manual": check_link_silence_manual,
    "link-drop-trajectory": check_link_drop_trajectory,
    # TODO: trajectory below the horizon -> el stops at the horizon limit, az continues,
    # horizon_limited reported. Needs the base orientation (true tilt) in the sim.
    "horizon-limit": skip("needs the simulated base orientation and horizon scenario"),
    # TODO: focus jog into a limit switch -> motion stops at the switch. Needs simulated limit
    # switches at configured positions.
    "focus-limit-switch": skip("needs simulated limit switches"),
    # TODO: no GPS fix -> no fix in telemetry (the ground station refuses to plan). Needs the
    # scripted NMEA stream with a no-fix scenario.
    "no-gps-fix": skip("needs the simulated GPS"),
    # TODO: feedback loss on an axis -> Fault with the axis named. Needs fault injection.
    "feedback-loss-fault": skip("needs feedback-loss fault injection"),
    # TODO: a limit switch stuck active -> the supervisor's response. Needs fault injection.
    "stuck-limit-switch": skip("needs stuck-limit-switch fault injection"),
}


def run_check(name, check, sim_path, protocol):
    print(f"== {name}")
    ctx = Context(sim_path, *protocol)
    try:
        check(ctx)
        ctx.close()
    except Skipped as reason:
        ctx.close()
        print(f"skip: {name}: {reason}")
        return True
    except (lc.CheckFailed, OSError) as failure:
        try:
            ctx.close()
        except lc.CheckFailed as error:
            failure = f"{failure}; {error}"
        print(f"FAIL: {name}: {failure}")
        return False
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__.strip().splitlines()[0])
    parser.add_argument("--sim", type=Path, default=DEFAULT_SIM,
                        help="the telescope-sim binary (default: %(default)s)")
    parser.add_argument("--only", choices=sorted(CHECKS), metavar="NAME",
                        help=f"run one check: {', '.join(CHECKS)}")
    args = parser.parse_args()
    if not os.access(args.sim, os.X_OK):
        print(f"error: {args.sim} is not an executable; build host/ first", file=sys.stderr)
        return 2

    names = [args.only] if args.only else list(CHECKS)
    with tempfile.TemporaryDirectory() as tmp:
        protocol = lc.generate_protocol(tmp)
        failed = [name for name in names if not run_check(name, CHECKS[name], args.sim, protocol)]
    if failed:
        print(f"{len(failed)} check(s) failed: {', '.join(failed)}")
        return 1
    print("all checks passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
