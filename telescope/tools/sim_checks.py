#!/usr/bin/env python3
"""End-to-end checks of telescope-sim over its real sockets.

Each check starts the simulator itself, in a fresh temporary directory with its own settings
file (and, for some, a scenario file written there), on a free command port (--port 0) and on
telemetry and truth ports this script binds. It talks to the simulator through link_client.py,
injects faults through the simulator's standard input, and asserts on responses, on telemetry,
on the simulator's log lines (stdout), and on the truth channel (the simulation's ground truth).
Prints ok:/FAIL: lines and exits 1 if any check failed. See telescope/README.md.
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
# The firmware's defaults that the checks rely on
# (components/core/include/core/config/default_config.hpp): azimuth and elevation, then focus.
HOLD_BAND_DEG = 0.4
FOCUS_HOLD_BAND_DEG = 3.0
# The firmware settles an axis on its measured angle (within the hold band) and cuts power then;
# the true angle also carries the feedback's error, the error of the boot offset read from it,
# and the coast after the power cut. True angles are held to the band plus this margin.
TRUE_ANGLE_MARGIN_DEG = 0.4
LINK_SILENCE_TIMEOUT_S = 3.0
TRAJECTORY_SETTLE_TIMEOUT_S = 5.0
HORIZON_LIMIT_DEG = 10.0
HORIZON_HYSTERESIS_DEG = 2.0
GPS_TIME_TO_FIX_S = 5.0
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

    def __init__(self, ctx, scenario=None):
        self.ctx = ctx
        self.lines = []
        self.lock = threading.Condition()
        args = [str(ctx.sim_path), "--settings", str(ctx.settings), "--port", "0",
                "--ota-port", "0", "--capture-port", "0", "--live-view-port", "0",
                "--telemetry-port", str(ctx.telemetry.port),
                "--truth-port", str(ctx.truth.port), "--log-port", "0"]
        if scenario is not None:
            args += ["--scenario", str(scenario)]
        # stdin stays open: it carries the fault commands (send).
        self.process = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        text=True, cwd=ctx.dir)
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

    def send(self, command):
        """Send one fault command line on the simulator's stdin; wait for its `event:` line."""
        first = self.line_count()
        self.process.stdin.write(command + "\n")
        self.process.stdin.flush()
        if self.wait_line(re.escape(f"event: {command}"), 2, first) is None:
            raise lc.CheckFailed(f"the simulator did not apply '{command}'")
        print(f"    sent: {command}")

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
        if self.process.stdin and not self.process.stdin.closed:
            try:
                self.process.stdin.close()
            except OSError:
                pass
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

    def start(self, scenario=None):
        """Start a simulator on this check's settings file, with a scenario file's text if any."""
        self.telemetry.clear()
        self.truth.clear()
        path = None
        if scenario is not None:
            path = self.dir / f"scenario-{len(self.sims)}.ini"
            path.write_text(scenario)
        sim = Sim(self, path)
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
        lc.expect(abs(errors[axis]) <= HOLD_BAND_DEG + TRUE_ANGLE_MARGIN_DEG,
                  f"true {axis} reaches its target within the {HOLD_BAND_DEG:g}° hold band "
                  f"plus {TRUE_ANGLE_MARGIN_DEG:g}° "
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
    lc.expect(abs(error) <= HOLD_BAND_DEG + TRUE_ANGLE_MARGIN_DEG,
              f"true az finishes the buffer within the {HOLD_BAND_DEG:g}° hold band "
              f"plus {TRUE_ANGLE_MARGIN_DEG:g}° "
              f"(true error {error:+.2f}°)")
    true = wait_for(ctx, None, "true az/el to stop",
                    lambda: (t := ctx.truth.latest()) and stopped(t) and unpowered(t) and t, 1)
    lc.expect(stopped(true) and unpowered(true), "the az and el servos are stopped and unpowered")
    link = sim.connect()
    mode = mode_name(ctx, telemetry(ctx, link))
    lc.expect(mode == "MODE_HOLD", f"a new connection sees MODE_HOLD in telemetry (got {mode})")
    link.close()


def focus_move(ctx, link, **kind):
    """Send a Focus move: go_to_deg=... or jog_deg=..."""
    return link.call(lc.request(ctx.pb, focus=ctx.pb.Focus(**kind)))


def clear_fault(ctx, link):
    return link.call(lc.request(ctx.pb, clear_fault=ctx.pb.ClearFault()))


def fault_name(ctx, message):
    reason = ctx.tpb.FaultReason
    return f"{reason.Kind.Name(message.fault.kind)} {ctx.tpb.Axis.Name(message.fault.axis)}"


def wait_telemetry(ctx, link, what, predicate, timeout):
    """Wait for a telemetry message for which `predicate` is true; return it."""
    ctx.telemetry.clear()
    return wait_for(ctx, link, what,
                    lambda: (m := ctx.telemetry.latest()) and predicate(m) and m, timeout)


def idle(ctx, link, seconds):
    """Wait `seconds`, pinging `link` at the start and then every KEEPALIVE_S so it stays alive."""
    end = time.monotonic() + seconds
    while (now := time.monotonic()) < end:
        ping(ctx, link)
        time.sleep(min(KEEPALIVE_S, end - now))


def check_horizon_limit(ctx):
    # A level base, so the tube's elevation is the elevation axis angle: start 6° above the
    # horizon limit (10°), well above the elevation low switch (-7°).
    start_el = HORIZON_LIMIT_DEG + 6.0
    sim = ctx.start(f"[el]\nstart_deg = {start_el:g}\n")
    link = sim.connect()
    true = truth(ctx, link)
    lc.expect(abs(true["tube_el_deg"] - start_el) < 0.01,
              f"true tube elevation starts at {start_el:g}° (got {true['tube_el_deg']:.2f}°)")
    lc.expect(not telemetry(ctx, link).horizon_limited, "no horizon limiting at the start")
    # Drive el down and az across at once (safety-supervisor.md, horizon rule: the elevation
    # permit blocks downward motion at the limit; azimuth is unaffected).
    lc.expect_accepted(manual_move(ctx, link, rate=(10.0, -10.0)),
                       "ManualMove rate az=10 el=-10 °/s", ctx.pb)
    wait_telemetry(ctx, link, "horizon_limited in telemetry", lambda m: m.horizon_limited, 5)
    # Let elevation coast to a stop, then watch it stay while az keeps turning.
    idle(ctx, link, 1)
    before = truth(ctx, link)
    idle(ctx, link, 1.5)
    after = truth(ctx, link)
    message = telemetry(ctx, link)
    # The limit is a soft floor (safety-supervisor.md, invariants): the IMU filter's lag
    # (100 ms at 10 °/s is 1°) and the servo's coast carry the tube a little below it.
    margin = 2.0
    lowest = min(before["tube_el_deg"], after["tube_el_deg"])
    print(f"    true tube elevation held at {after['tube_el_deg']:.2f}° "
          f"(limit {HORIZON_LIMIT_DEG:g}°)")
    lc.expect(lowest >= HORIZON_LIMIT_DEG - margin,
              f"elevation stops at the horizon limit: true tube elevation {lowest:.2f}° "
              f">= {HORIZON_LIMIT_DEG - margin:g}°")
    # The setpoint freezes when the limit latches. The tube has run ahead of it by then, so the
    # firmware drives it back up to the setpoint: it rests above the limit, but inside the
    # latch's hysteresis.
    lc.expect(lowest <= HORIZON_LIMIT_DEG + HORIZON_HYSTERESIS_DEG,
              f"elevation went down to the limit (true tube elevation {lowest:.2f}°)")
    el_drift = abs(after["el"]["axis_deg"] - before["el"]["axis_deg"])
    lc.expect(el_drift < 0.2, f"elevation stays put at the limit (moved {el_drift:.3f}° in 1.5 s)")
    lc.expect(not after["el"]["low_switch"], "the elevation low switch is not reached")
    az_moved = after["az"]["axis_deg"] - before["az"]["axis_deg"]
    lc.expect(az_moved > 10.0, f"azimuth keeps moving (az moved {az_moved:+.1f}° in 1.5 s)")
    lc.expect(message.horizon_limited, "telemetry reports horizon_limited")
    mode = mode_name(ctx, message)
    lc.expect(mode == "MODE_MANUAL",
              f"no fault: the mode stays MANUAL (got {mode}; logged {sim.modes()})")
    # Moving back up is allowed.
    lc.expect_accepted(manual_move(ctx, link, rate=(0.0, 10.0)),
                       "ManualMove rate az=0 el=+10 °/s", ctx.pb)
    up = wait_for(ctx, link, "true tube elevation to rise above the limit plus hysteresis",
                  lambda: (t := ctx.truth.latest()) and t["tube_el_deg"] > HORIZON_LIMIT_DEG + 4
                  and t, 5)
    lc.expect(up["tube_el_deg"] > HORIZON_LIMIT_DEG + 4, "elevation moves up again")
    wait_telemetry(ctx, link, "horizon_limited to clear", lambda m: not m.horizon_limited, 2)
    lc.expect_accepted(manual_move(ctx, link, stop=True), "ManualMove stop", ctx.pb)
    link.close()


def check_sag_in_hold(ctx):
    # An unbalanced tube sinks whenever the elevation servo is off, as it is in Hold: past the
    # horizon limit, which has no output to stop, and down to the hard stop (-10°).
    start_el, stop_el = 20.0, -10.0
    sim = ctx.start(f"[el]\nstart_deg = {start_el:g}\ngear_load = low\nsag_dps = 10\n")
    link = sim.connect()
    wait_for(ctx, link, "the tube to sink to its low stop",
             lambda: (t := ctx.truth.latest()) and t["el"]["at_low_stop"], 5)
    idle(ctx, link, 0.5)
    el = truth(ctx, link)["el"]
    message = telemetry(ctx, link)
    print(f"    true elevation sank from {start_el:g}° to {el['axis_deg']:.2f}°")
    lc.expect(abs(el["axis_deg"] - stop_el) < 0.05 and el["low_switch"],
              f"the tube rests on its low stop at {stop_el:g}°, the low switch pressed")
    mode = mode_name(ctx, message)
    lc.expect(mode == "MODE_HOLD" and not message.HasField("fault"),
              f"no fault: the mode stays HOLD (got {mode}; logged {sim.modes()})")
    lc.expect(message.horizon_limited, "telemetry reports horizon_limited")
    lc.expect(message.el.limit_low, "telemetry reports the elevation low limit")
    lc.expect(el["pulse_us"] is None and not message.el.HasField("output_pulse_us"),
              "the el servo is unpowered")
    # Angles count from boot, where the tube was at start_el: they still agree.
    error = message.el.angle_deg + start_el - el["axis_deg"]
    lc.expect(abs(error) <= 0.5, f"the measured elevation followed the tube (off by {error:+.2f}°)")
    lc.expect_accepted(manual_move(ctx, link, rate=(0.0, 10.0)),
                       "ManualMove rate az=0 el=+10 °/s", ctx.pb)
    up = wait_for(ctx, link, "true elevation to rise above 0°",
                  lambda: (t := ctx.truth.latest()) and t["el"]["axis_deg"] > 0.0 and t, 3)
    lc.expect(not up["el"]["low_switch"], "elevation drives up off its stop again")
    link.close()


def check_elevation_high_switch(ctx):
    # Elevation starts 7° below its high switch (82°, hard stop at 85°).
    sim = ctx.start("[el]\nstart_deg = 75\n")
    link = sim.connect()
    truth(ctx, link)
    lc.expect_accepted(manual_move(ctx, link, rate=(0.0, 10.0)),
                       "ManualMove rate az=0 el=+10 °/s", ctx.pb)
    wait_for(ctx, link, "the elevation high switch",
             lambda: (t := ctx.truth.latest()) and t["el"]["high_switch"], 5)
    idle(ctx, link, 1)
    true = truth(ctx, link)
    el = true["el"]
    message = telemetry(ctx, link)
    print(f"    true elevation stopped at {el['axis_deg']:.2f}° (switch at 82°, stop at 85°)")
    lc.expect(stopped(true, ("el",)), "elevation is stopped at the switch")
    lc.expect(82.0 <= el["axis_deg"] <= 84.0 and not el["at_high_stop"],
              f"elevation stops between its switch and its hard stop ({el['axis_deg']:.2f}°)")
    mode = mode_name(ctx, message)
    lc.expect(mode == "MODE_MANUAL", f"no fault: the mode stays MANUAL (got {mode})")
    lc.expect(message.el.limit_high, "telemetry reports the elevation high limit")
    lc.expect_accepted(manual_move(ctx, link, rate=(0.0, -10.0)),
                       "ManualMove rate az=0 el=-10 °/s", ctx.pb)
    down = wait_for(ctx, link, "the elevation high switch to release",
                    lambda: (t := ctx.truth.latest()) and not t["el"]["high_switch"] and t, 3)
    lc.expect(down["el"]["axis_deg"] < 82.0, "elevation moves down off the switch")
    link.close()


def check_focus_limit_switch(ctx):
    # Focus starts 20° above its low switch (-190°, hard stop at -200°).
    sim = ctx.start("[focus]\nstart_deg = -170\n")
    link = sim.connect()
    start = truth(ctx, link)["focus"]["axis_deg"]
    # A jog to 60° below the start: past the switch and the stop.
    lc.expect_accepted(focus_move(ctx, link, jog_deg=-60.0), "Focus jog -60°", ctx.pb)
    wait_for(ctx, link, "the focus low switch",
             lambda: (t := ctx.truth.latest()) and t["focus"]["low_switch"], 5)
    true = wait_for(ctx, link, "focus to stop",
                    lambda: (t := ctx.truth.latest()) and stopped(t, ("focus",)) and t, 3)
    idle(ctx, link, 0.5)
    true = truth(ctx, link)
    focus = true["focus"]
    print(f"    true focus stopped at {focus['axis_deg']:.2f}° (switch at -190°, stop at -200°)")
    lc.expect(stopped(true, ("focus",)), "focus stays stopped at the switch")
    lc.expect(focus["low_switch"], "the focus low switch is pressed")
    lc.expect(not focus["at_low_stop"] and focus["axis_deg"] > -200.0,
              f"focus stops before its hard stop (true {focus['axis_deg']:.2f}°)")
    lc.expect(focus["axis_deg"] < start - 15.0,
              f"focus moved down to the switch (true {focus['axis_deg'] - start:+.1f}°)")
    message = telemetry(ctx, link)
    lc.expect(message.focus.limit_low, "telemetry reports the focus low limit")
    mode = mode_name(ctx, message)
    lc.expect(mode == "MODE_HOLD", f"no fault: the mode stays HOLD (got {mode})")
    # The switch ends the move: no target left, the servo unpowered, nothing "moving".
    lc.expect(not message.focus.HasField("setpoint_deg"),
              "the blocked move ends: no focus setpoint in telemetry")
    lc.expect(not message.focus.HasField("output_pulse_us"),
              "telemetry reports the focus servo stopped")
    lc.expect(unpowered(true, ("focus",)), "the focus servo is unpowered (truth pulse_us null)")
    lc.expect_accepted(link.call(lc.request(ctx.pb, config_save=ctx.pb.ConfigSave())),
                       "ConfigSave after the blocked move", ctx.pb)
    # Away from the switch: the high direction is still allowed. The jog is relative to the
    # measured angle, and settles within the hold band of it.
    measured = message.focus.angle_deg
    lc.expect_accepted(focus_move(ctx, link, jog_deg=30.0), "Focus jog +30°", ctx.pb)
    wait_for(ctx, link, "focus to move up and settle",
             lambda: (t := ctx.truth.latest()) and t["focus"]["axis_deg"] > focus["axis_deg"] + 20
             and stopped(t, ("focus",)), 5)
    idle(ctx, link, 0.5)
    away = truth(ctx, link)
    error = telemetry(ctx, link).focus.angle_deg - (measured + 30.0)
    lc.expect(abs(error) <= FOCUS_HOLD_BAND_DEG,
              f"the jog away reaches its target within the {FOCUS_HOLD_BAND_DEG:g}° hold band "
              f"(measured error {error:+.2f}°, true move "
              f"{away['focus']['axis_deg'] - focus['axis_deg']:+.2f}°)")
    lc.expect(not away["focus"]["low_switch"], "the focus low switch is released")
    link.close()


def watch_gps(ctx, link, seconds):
    """Watch telemetry for `seconds`; return the elapsed time of the first fix, or None."""
    began = time.monotonic()
    ctx.telemetry.clear()
    next_ping = began + KEEPALIVE_S
    while (now := time.monotonic()) - began < seconds:
        message = ctx.telemetry.latest()
        if message is not None and message.HasField("gps"):
            return now - began
        if now >= next_ping:
            ping(ctx, link)
            next_ping = now + KEEPALIVE_S
        time.sleep(0.02)
    return None


def check_no_gps_fix(ctx):
    # Default scenario: the receiver fixes 5 s after startup.
    sim = ctx.start()
    link = sim.connect()
    fixed_after = watch_gps(ctx, link, GPS_TIME_TO_FIX_S + 2)
    lc.expect(fixed_after is not None,
              f"with the default scenario telemetry reports a fix by {GPS_TIME_TO_FIX_S + 2:g} s")
    lc.expect(truth(ctx, link)["gps_fix"], "the truth channel reports the fix")
    message = telemetry(ctx, link)
    print(f"    default scenario: fix at {message.gps.lat_deg:.4f}, {message.gps.lon_deg:.4f}")
    link.close()
    sim.stop()

    sim = ctx.start("[gps]\nnever_fix = true\n")
    link = sim.connect()
    lc.expect(watch_gps(ctx, link, 8.0) is None,
              "with never_fix telemetry reports no fix over 8 s")
    lc.expect(not truth(ctx, link)["gps_fix"], "the truth channel reports no fix")
    print("    (the ground station's refusal to plan without a fix is not built yet)")
    # The receiver fixes once allowed to: the fix in telemetry comes from the receiver.
    sim.send("gps_fix on")
    lc.expect(watch_gps(ctx, link, 3.0) is not None,
              "after gps_fix on telemetry reports a fix within 3 s")
    link.close()


def expect_fault(ctx, link, sim, first_line, kind, axis):
    """Wait for Fault with a reason; check every servo is unpowered."""
    message = wait_telemetry(ctx, link, "MODE_FAULT in telemetry",
                             lambda m: m.mode == ctx.tpb.MODE_FAULT, 2)
    got = fault_name(ctx, message)
    lc.expect(got == f"{kind} {axis}", f"telemetry fault is {kind} on {axis} (got {got})")
    lc.expect(sim.wait_line(r"mode fault", 0.5, first_line) is not None,
              f"the simulator logs mode fault (logged {sim.modes(first_line)})")
    true = wait_for(ctx, link, "every servo to lose power",
                    lambda: (t := ctx.truth.latest()) and unpowered(t, AXES) and t, 1)
    lc.expect(unpowered(true, AXES), "every servo is unpowered (truth pulse_us null)")
    return message


def expect_clear_fault(ctx, link):
    lc.expect_accepted(clear_fault(ctx, link), "ClearFault with no fault condition", ctx.pb)
    message = wait_telemetry(ctx, link, "MODE_HOLD in telemetry",
                             lambda m: m.mode == ctx.tpb.MODE_HOLD, 2)
    lc.expect(message.mode == ctx.tpb.MODE_HOLD, "after ClearFault the mode is HOLD")


def check_feedback_loss_fault(ctx):
    sim = ctx.start()
    link = sim.connect()
    start_rate_move(ctx, link, (10.0, 5.0))
    first_line = sim.line_count()
    sim.send("feedback_lost el on")
    message = expect_fault(ctx, link, sim, first_line, "KIND_FEEDBACK_LOST", "AXIS_EL")
    lc.expect(not message.el.feedback_ok, "telemetry reports el feedback not ok")
    # safety-supervisor.md: ClearFault is refused while the cause is still active.
    lc.expect_rejected(ctx.pb, clear_fault(ctx, link), "REJECT_REASON_FAULT_ACTIVE",
                       "ClearFault with the feedback still lost")
    sim.send("feedback_lost el off")
    wait_telemetry(ctx, link, "el feedback ok in telemetry", lambda m: m.el.feedback_ok, 2)
    expect_clear_fault(ctx, link)
    idle(ctx, link, 0.5)
    true = truth(ctx, link)
    lc.expect(stopped(true, AXES) and unpowered(true, AXES), "nothing moves after the fault")
    link.close()


def check_stuck_limit_switch(ctx):
    # One switch held pressed is a blocked direction, not a fault; the scenario presses the el
    # high switch 1 s in. Both switches of one axis pressed at once is LimitSwitchStuck
    # (safety-supervisor.md, fault conditions).
    sim = ctx.start("[events]\nat = 1 switch_stuck el high pressed\n")
    lc.expect(sim.wait_line(r"event: switch_stuck el high pressed", 3) is not None,
              "the scenario's event is applied")
    link = sim.connect()
    message = wait_telemetry(ctx, link, "el limit_high in telemetry", lambda m: m.el.limit_high, 2)
    mode = mode_name(ctx, message)
    lc.expect(mode == "MODE_HOLD", f"one switch held pressed is no fault (mode {mode})")
    first_line = sim.line_count()
    sim.send("switch_stuck el low pressed")
    message = expect_fault(ctx, link, sim, first_line, "KIND_LIMIT_SWITCH_STUCK", "AXIS_EL")
    lc.expect(message.el.limit_low and message.el.limit_high,
              "telemetry reports both el switches active")
    lc.expect_rejected(ctx.pb, clear_fault(ctx, link), "REJECT_REASON_FAULT_ACTIVE",
                       "ClearFault with both switches still pressed")
    sim.send("switch_stuck el low off")
    sim.send("switch_stuck el high off")
    wait_telemetry(ctx, link, "the el switches to release",
                   lambda m: not m.el.limit_low and not m.el.limit_high, 2)
    expect_clear_fault(ctx, link)
    link.close()


CHECKS = {
    "config-round-trip": check_config_round_trip,
    "corrupt-config": check_corrupt_config,
    "config-bounds": check_config_bounds,
    "manual-go-to": check_manual_go_to,
    "link-drop-manual": check_link_drop_manual,
    "link-silence-manual": check_link_silence_manual,
    "link-drop-trajectory": check_link_drop_trajectory,
    "horizon-limit": check_horizon_limit,
    "sag-in-hold": check_sag_in_hold,
    "elevation-high-switch": check_elevation_high_switch,
    "focus-limit-switch": check_focus_limit_switch,
    "no-gps-fix": check_no_gps_fix,
    "feedback-loss-fault": check_feedback_loss_fault,
    "stuck-limit-switch": check_stuck_limit_switch,
}


def run_check(name, check, sim_path, protocol):
    print(f"== {name}")
    ctx = Context(sim_path, *protocol)
    try:
        check(ctx)
        ctx.close()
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
