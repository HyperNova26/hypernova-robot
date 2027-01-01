#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M4 단일 다리 수신 시험. 가상 MCU와 설치된 bench_observer만 사용합니다."""
import argparse
from contextlib import ExitStack
import csv
import hashlib
import json
import os
from pathlib import Path
import secrets
import struct
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from hn_sim_interfaces.msg import BenchFrame, Frame, Request

from bench_fixture import AXES, BOARDS, LEGS, Fixture, steady_ms, trace_samples

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "hn_motion_guard/test"))
from sim_support import require_local_domain, terminate


RX, DIAG = "/sim/m4/rx", "/sim/m4/diagnostics"
TX = {"/sim/m4/tx": BenchFrame, "/sim/m3/tx": Frame}
BUSES = {"PCBA": ("USART2", "USART3", "UART4", "UART5"), "R7": ("UART4", "USART1", "USART3", "UART5")}


def check_diagnostics(d, previous):
    """Check each ROS report and each CSV row independently, including timer-only transitions."""
    assert d["bench_version"] == "1" and d["motion_allowed"] == d["restart_allowed"] == "false", d
    assert d["body_support"] == "UNKNOWN", d
    states = {d[k + ".state"] for k in ("status", *AXES)}
    if d["event"] == "START":
        expected = "STARTING"
    elif d["link"] != "CONNECTED":
        expected = {"WAITING": "WAITING", "LOST": "NEED_GENERATION"}[d["link"]]
    elif "STALE" in states:
        expected = "STALE"
    elif "INVALID" in states:
        expected = "INVALID"
    elif states != {"VALID"} or not all(d[key] for key in ("estop", "contactor", "bus_volts")):
        expected = "UNMEASURED"
    else:
        expected = "OBSERVED"
    assert d["observation"] == expected, d
    hazards = []
    if d["estop_latched"] == "true":
        hazards.append("ESTOP")
    if d["unexpected_activity"] == "true":
        hazards.append("UNEXPECTED_ACTIVITY")
    if int(d["faults_latched"]):
        hazards.append("BOARD_FAULT")
    hazards.extend(a.upper() + "_FAULT" for a in AXES if int(d[a + ".fault_latched"]))
    assert d["hazards"] == "|".join(hazards), d
    if previous and previous["hazards"]:
        assert set(previous["hazards"].split("|")) <= set(hazards), d
        assert all(d[k] == previous[k] for k in ("first_hazard", "first_hazard_ms")), d
    elif hazards:
        assert d["first_hazard"] == hazards[0] and d["first_hazard_ms"] == d["ms"], d
    else:
        assert d["first_hazard"] == d["first_hazard_ms"] == "", d
    if hazards:
        return DiagnosticStatus.ERROR
    if expected in ("NEED_GENERATION", "STALE"):
        return DiagnosticStatus.STALE
    if expected != "OBSERVED" or d["event"] == "REJECT" or d["writer_ready"] != "true":
        return DiagnosticStatus.WARN
    return DiagnosticStatus.OK


class Bench:
    def __init__(self, stack, args, record):
        run = secrets.randbelow(2**31 - 1) + 1
        source = "MUJOCO" if args.trace else "SIM_MCU"
        self.fixture = Fixture(run, args.board, args.leg, source)
        self.params = dict(run_id=str(run), board=args.board, leg=args.leg, source=source)
        self.node = rclpy.create_node("bench_mcu")
        stack.callback(self.node.destroy_node)
        self.diag, self.packets, self.events, self.tx = {}, [], [], []
        self.checks = self.rejections = 0
        self.rx = self.node.create_publisher(BenchFrame, RX, 32)
        self.node.create_subscription(DiagnosticArray, DIAG, self.report, 64)
        probe = QoSProfile(depth=64, reliability=ReliabilityPolicy.BEST_EFFORT)
        for topic, msg in TX.items():
            self.node.create_subscription(msg, topic, self.tx.append, probe)
        self.request = self.node.create_publisher(Request, "/sim/m3/request", 10)
        self.bind = self.node.create_publisher(Request, "/sim/m3/bind", 10)
        self.replay = self.node.create_publisher(String, "/sim/m3/inject", 10)
        if args.bundle:
            launcher = Path(__file__).resolve().parents[3] / "runtime/jetson/observe.py"
            cmd = [sys.executable, "-IB", launcher, "--bundle", args.bundle, "--sha256", args.sha256,
                   "--board", args.board, "--leg", args.leg, "--run-id", str(run),
                   "--domain", os.environ["ROS_DOMAIN_ID"], "--record", str(record)]
        else:
            path = Path(get_package_prefix("hn_device")) / "lib/hn_device/bench_observer"
            cmd = [str(path), "--ros-args"]
            for key, value in dict(self.params, record_path=record).items():
                cmd.extend(["-p", f"{key}:={value}"])
        self.child = subprocess.Popen(cmd)
        stack.callback(terminate, self.child)
        # A local match can precede the remote graph's discovery of the publisher.
        self.wait(lambda: self.diag.get("writer_ready") == "true" and
                  self.rx.get_subscription_count() == 1, 6)
        self.graph()
        self.origin = steady_ms() - 1000
        self.last_tick = 0

    def report(self, msg):
        assert len(msg.status) == 1
        status = msg.status[0]
        values = status.values
        d = {v.key: v.value for v in values}
        assert len(d) == len(values) and self.params.items() <= d.items(), d
        assert status.message == d["link"] and status.level == check_diagnostics(d, self.diag), d
        if d["event"] not in ("START", "TICK"):
            self.packets.append(d)
        self.diag = d

    def tick(self):
        self.last_tick = max(self.last_tick + 1, steady_ms() - self.origin)
        return self.last_tick

    def no_tx(self):
        assert not self.tx, "unexpected MCU transmission"
        for topic in (*TX, "/sim/m3/cmd_vel", "/sim/m3/joint_cmd", "/cmd_vel", "/joint_cmd"):
            assert self.node.count_publishers(topic) == 0, topic

    def graph(self):
        self.no_tx()
        node = self.node
        meta = {"/parameter_events", "/rosout"}
        outputs = dict(node.get_publisher_names_and_types_by_node("bench_observer", "/"))
        inputs = dict(node.get_subscriber_names_and_types_by_node("bench_observer", "/"))
        assert outputs.keys() - meta == {DIAG} and inputs.keys() - meta == {RX}, (outputs, inputs)
        for topic, owner in ((RX, "bench_mcu"), (DIAG, "bench_observer")):
            pubs = node.get_publishers_info_by_topic(topic)
            assert [(p.node_name, p.node_namespace) for p in pubs] == [(owner, "/")], pubs
        assert all(p.get_subscription_count() == 0 for p in (self.request, self.bind, self.replay))
        self.checks += 1

    def wait(self, condition, timeout=1.0):
        deadline = time.monotonic() + timeout
        while not condition():
            assert self.child.poll() is None, f"bench_observer exited {self.child.returncode}"
            remaining = deadline - time.monotonic()
            assert remaining > 0, f"timeout: {self.diag}"
            rclpy.spin_once(self.node, timeout_sec=min(remaining, .02))
            self.no_tx()

    def until(self, deadline):
        while (remaining := deadline - time.monotonic()) > 0:
            assert self.child.poll() is None, f"bench_observer exited {self.child.returncode}"
            rclpy.spin_once(self.node, timeout_sec=min(remaining, .02))
            self.no_tx()

    def send(self, frame, event):
        before = len(self.packets)
        self.rx.publish(frame)
        self.wait(lambda: len(self.packets) > before)
        d = self.packets[-1]
        self.rejections += int(event == "REJECT")
        assert d["event"] == event and int(d["rejected"]) == self.rejections, d
        assert int(d["input.captured_ms"]) == frame.captured_ms and int(d["input.id"]) == frame.frame.id, d
        assert int(d["input.len"]) == frame.frame.len and d["input.hex"] == bytes(frame.frame.data).hex(), d
        if event == "REJECT":
            assert d["last_rejection"], d
        self.graph()
        return d

    def phase(self, name):
        # Only simulated upstream requests. No CAN, velocity or joint command publisher.
        self.graph()
        for kind in (Request.ACQUIRE_AUTO, Request.ACQUIRE_TELEOP, Request.TELEOP):
            req = Request(run_id=self.fixture.host_boot, generation=self.fixture.generation,
                          seq=1 + len(self.events) * 10 + kind, issued_ms=steady_ms(), kind=kind, deadman=True)
            req.twist.linear.x = .25
            self.request.publish(req)
            if kind == Request.ACQUIRE_AUTO:
                self.bind.publish(req)
        self.replay.publish(String(data="replay"))
        self.events.append(dict(phase=name, **self.diag))
        print(f"  {name}: {self.diag['link']} / {self.diag['stop']}", flush=True)

    def check_axes(self, d, seq):
        bus = BUSES[d["board"]][LEGS.index(d["leg"])]
        for i, axis in enumerate(AXES):
            assert d[axis + ".name"] == f"{d['leg']}_{axis}_joint" and d[axis + ".bus"] == bus, d
            assert int(d[axis + ".motor_id"]) == i and int(d[axis + ".seq"]) == seq, d
            assert d[axis + ".state"] == "VALID", d
        moving = any(abs(float(d[a + ".velocity"])) > .02 for a in AXES)
        assert d["stop"] == ("MOVING" if moving else "STOPPED"), d


def exercise(g, *, staged=False):
    f = g.fixture
    d = g.diag
    assert d["link"] == "WAITING" and d["stop"] == "UNKNOWN"
    assert all(d[k + ".state"] == "UNAVAILABLE" for k in (*AXES, "status", "imu")), d
    assert all(d[a + ".position"] == d[a + ".velocity"] == "" for a in AXES), d
    g.phase("waiting")
    # Two writers with the same node name must not pass the endpoint check.
    second = g.node.create_publisher(BenchFrame, RX, 1)
    try:
        g.wait(lambda: g.diag["writer_ready"] == "false" and second.get_subscription_count() == 1, 3)
        second.publish(f.status(1, g.tick()))
        g.wait(lambda: len(g.packets) == 1)
        g.rejections += 1
        assert g.packets[-1]["event"] == "REJECT" and g.packets[-1]["link"] == "WAITING"
    finally:
        g.node.destroy_publisher(second)
    g.wait(lambda: g.diag["writer_ready"] == "true", 3)
    g.phase("second writer rejected")
    g.send(f.feedback(1, g.tick()), "REJECT")
    for field, value in (("firmware", "unknown"), ("source", "MUJOCO"), ("leg", LEGS[(LEGS.index(f.leg) + 1) % 4])):
        bad = f.status(1, g.tick())
        setattr(bad, field, value)
        assert g.send(bad, "REJECT")["link"] == "WAITING"
    other = Fixture(f.host_boot, "R7" if d["board"] == "PCBA" else "PCBA", f.leg)
    assert g.send(other.status(1, g.tick()), "REJECT")["link"] == "WAITING"
    g.phase("foreign metadata and board rejected")
    d = g.send(f.status(1, g.tick(), bus_mv=24125), "STATUS")
    assert d["link"] == "CONNECTED" and d["status.state"] == "VALID" and d["stop"] == "UNKNOWN", d
    assert float(d["bus_volts"]) == 24.125 and float(d["battery_fraction"]) == .75
    assert d["estop"] == d["contactor"] == "false", d
    d = g.send(f.imu(1, g.tick()), "IMU")
    assert d["imu.state"] == "VALID" and int(d["imu.seq"]) == 1, d
    d = g.send(f.feedback(1, g.tick(), dq=(.02, 0., -.02), effort=(-.15, .125, 0.),
                          temperature=(25.5, 24., 21.)), "FB")
    g.check_axes(d, 1)
    assert d["stop"] == "STOPPED" and float(d["hip.effort"]) == -.15 and float(d["hip.temperature"]) == 25.5
    g.phase("healthy")
    g.send(f.host_heartbeat(1), "REJECT")
    g.send(f.feedback(1, g.tick()), "REJECT")
    corrupt = f.feedback(2, g.tick())
    corrupt.frame.data[62] ^= 1
    g.send(corrupt, "REJECT")
    d = g.send(f.feedback(2, g.tick(), captured_ms=steady_ms() - 500), "REJECT")
    assert int(d["hip.seq"]) == 1
    g.phase("host frame, duplicate, CRC and late capture rejected")
    d = g.send(f.status(2, g.tick(), valid=0), "STATUS")
    assert all(d[key] == "" for key in ("estop", "contactor", "bus_volts", "battery_fraction")), d
    g.send(f.status(3, g.tick()), "STATUS")
    d = g.send(f.feedback(2, g.tick(), dq=(0., -.021, 0.)), "FB")
    g.check_axes(d, 2)
    assert d["stop"] == "MOVING"
    g.phase("moving")
    d = g.send(f.feedback(3, g.tick(), valid=5), "FB")
    assert d["thigh.state"] == "INVALID" and d["hip.state"] == d["calf.state"] == "VALID", d
    assert d["stop"] == "UNKNOWN"
    g.phase("missing axis")
    g.until(time.monotonic() + .075)
    g.send(f.status(4, g.tick()), "STATUS")
    g.wait(lambda: all(g.diag[k + ".state"] == "STALE" for k in (*AXES, "imu")))
    assert g.diag["status.state"] == "VALID" and g.diag["stop"] == "UNKNOWN", g.diag
    g.phase("stale feedback with fresh status")
    g.wait(lambda: g.diag["link"] == "LOST")
    assert g.diag["stop"] == "UNKNOWN"
    g.phase("disconnected")
    g.send(f.status(5, g.tick()), "REJECT")
    f.generation = f.mcu_boot = 2
    d = g.send(f.feedback(1, g.tick()), "REJECT")
    assert d["link"] == "LOST"
    d = g.send(f.status(1, g.tick()), "STATUS")
    assert d["link"] == "CONNECTED" and d["stop"] == "UNKNOWN" and int(d["generation"]) == 2, d
    assert all(d[a + ".state"] == "UNAVAILABLE" for a in AXES), d
    d = g.send(f.feedback(4, g.tick(), generation=1, mcu_boot=1), "REJECT")
    assert int(d["generation"]) == 2 and d["stop"] == "UNKNOWN", d
    g.phase("new generation, old feedback rejected")
    d = g.send(f.feedback(1, g.tick(), fault=(0, 0, 16)), "FB")
    assert d["calf.state"] == "INVALID" and int(d["calf.fault"]) == 16 and d["stop"] == "UNKNOWN", d
    assert d["first_hazard"] == d["hazards"] == "CALF_FAULT" and d["first_hazard_ms"] == d["ms"], d
    first_ms = d["ms"]
    g.phase("axis fault")
    g.check_axes(g.send(f.feedback(2, g.tick()), "FB"), 2)
    d = g.send(f.status(2, g.tick(), flags=1, fault_bits=4), "STATUS")
    assert d["estop"] == d["estop_latched"] == "true" and int(d["faults"]) == 4, d
    assert d["hazards"] == "ESTOP|BOARD_FAULT|CALF_FAULT" and d["first_hazard_ms"] == first_ms, d
    g.phase("E-stop")
    d = g.send(f.status(3, g.tick()), "STATUS")
    assert d["estop"] == "false" and d["estop_latched"] == "true", d
    g.wait(lambda: g.diag["link"] == "LOST")
    f.generation = f.mcu_boot = 3
    g.send(f.status(1, g.tick()), "STATUS")
    d = g.send(f.feedback(1, g.tick()), "FB")
    g.check_axes(d, 1)
    assert d["estop_latched"] == "true" and int(d["generation"]) == 3 and d["link"] == "CONNECTED", d
    assert int(d["calf.fault_latched"]) == 16 and int(d["faults_latched"]) == 4, d
    g.phase("restored, E-stop latch retained")
    # A same-name replacement cannot mix fresh feedback with the old MCU's status.
    g.node.destroy_publisher(g.rx)
    g.wait(lambda: g.diag["writer_ready"] == "false", 3)
    assert g.diag["link"] == "LOST" and g.diag["stop"] == "UNKNOWN", g.diag
    g.rx = g.node.create_publisher(BenchFrame, RX, 32)
    g.wait(lambda: g.diag["writer_ready"] == "true" and g.rx.get_subscription_count() == 1, 3)
    assert g.send(f.feedback(2, g.tick()), "REJECT")["stop"] == "UNKNOWN"
    g.send(f.status(2, g.tick()), "REJECT")
    f.generation = f.mcu_boot = 4
    assert g.send(f.status(1, g.tick()), "STATUS")["hip.state"] == "UNAVAILABLE"
    g.check_axes(g.send(f.feedback(1, g.tick()), "FB"), 1)
    g.phase("replacement writer bound to fresh generation")
    if staged:
        # A simulated MCU reporting activity is a fault in this receive-only profile.
        d = g.send(f.status(2, g.tick(), accepted=1, applied=1), "STATUS")
        assert d["stop"] == "STOPPED" and d["observation"] == "OBSERVED", d
        assert d["unexpected_activity"] == "true" and d["accepted"] == d["applied"] == "1", d
        assert d["hazards"] == "ESTOP|UNEXPECTED_ACTIVITY|BOARD_FAULT|CALF_FAULT", d
        assert d["first_hazard"] == "CALF_FAULT" and d["first_hazard_ms"] == first_ms, d
        g.phase("unexpected control activity")
    return {}


def arm_capture(g, args):
    """Replay the actual Cortex-M4 observations through the independent SIM IF-12 fixture."""
    manifest = json.loads((args.bundle / "manifest.json").read_bytes())
    capture = args.capture.read_bytes()
    digest = hashlib.sha256(capture).hexdigest()
    assert digest == manifest["observations_sha256"] and len(capture) == 416
    assert struct.unpack_from("<3I", capture) == (manifest["board_id"], manifest["config"], manifest["revision"])
    leg = LEGS.index(args.leg)
    for phase in (0, 1):
        slots = range(leg * 3, leg * 3 + 3)
        values = [struct.unpack_from("<Iiii", capture, 32 + 16 * (phase * 12 + i)) for i in slots]
        ids, q, dq, tau = zip(*values)
        assert [code & 255 for code in ids] == list(slots)
        faults = [code >> 8 for code in ids]
        assert all(bool(f) == bool(phase) for f in faults)
        seq = 2 + phase
        pos, vel, effort = ([x / 1000 for x in vals] for vals in (q, dq, tau))
        frame = g.fixture.feedback(seq, g.tick(), pos, vel, effort=effort, fault=faults)
        d = g.send(frame, "FB")
        assert int(d["config"]) == manifest["config"] and d["first_hazard"] == "CALF_FAULT"
        if not phase:
            g.check_axes(d, seq)
        for i, axis in enumerate(AXES):
            assert int(d[axis + ".fault"]) == faults[i]
            assert d[axis + ".bus"] == manifest["ports"][leg]
            if phase:
                assert d[axis + ".state"] == "INVALID" and d[axis + ".position"] == ""
            else:
                for field, expected in (("position", pos), ("velocity", vel), ("effort", effort)):
                    assert abs(float(d[axis + "." + field]) - expected[i]) < 1e-6
        g.phase("ARM faults" if phase else "ARM observations")
    return digest


def physics(g, path):
    f = g.fixture
    samples = list(trace_samples(path, f.leg))
    errors = {"position": 0., "velocity": 0.}
    start = time.monotonic()
    for step, (q, dq) in enumerate(samples):
        g.until(start + step * .02)
        seq, tick = step + 1, 1000 + step * 20
        status = g.send(f.status(seq, tick), "STATUS")
        assert int(status["status.seq"]) == seq and status["status.state"] == "VALID", status
        d = g.send(f.feedback(seq, tick, q, dq), "FB")
        g.check_axes(d, seq)
        for key, values in (("position", q), ("velocity", dq)):
            for axis, expected in zip(AXES, values):
                error = abs(float(d[f"{axis}.{key}"]) - expected)
                assert error <= .000500001, (step, axis, key, error)
                errors[key] = max(errors[key], error)
    assert len(samples) == 200 and not g.rejections
    return {"samples": len(samples), "max_position_error_rad": errors["position"],
            "max_velocity_error_rad_s": errors["velocity"]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--board", choices=BOARDS, required=True)
    parser.add_argument("--leg", choices=LEGS, required=True)
    parser.add_argument("--output", required=True, type=Path)
    profile = parser.add_mutually_exclusive_group()
    profile.add_argument("--trace", type=Path)
    profile.add_argument("--bundle", type=Path)
    parser.add_argument("--sha256")
    parser.add_argument("--capture", type=Path)
    args = parser.parse_args()
    if len({args.bundle is None, args.sha256 is None, args.capture is None}) != 1:
        parser.error("--bundle, --sha256 and --capture must be supplied together")
    if not __debug__:
        parser.error("run without -O to enable test assertions")
    record = args.output.resolve().with_suffix(".csv")
    if args.output.exists() or record.exists() or record == args.output.resolve():
        parser.error("JSON and CSV outputs must be new, distinct files")
    require_local_domain()
    rclpy.init(args=[])
    try:
        with ExitStack() as stack:
            g = Bench(stack, args, record)
            results = physics(g, args.trace) if args.trace else exercise(g, staged=bool(args.bundle))
            if args.bundle:
                results["manifest_sha256"] = args.sha256
                results["observations_sha256"] = arm_capture(g, args)
            g.until(time.monotonic() + .06)
            g.graph()
            terminate(g.child)
            # Drain queued traffic from shutdown before checking the transmission count.
            end = time.monotonic() + .08
            while time.monotonic() < end:
                rclpy.spin_once(g.node, timeout_sec=.01)
                g.no_tx()
    finally:
        rclpy.shutdown()
    with record.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    assert all(None not in r and None not in r.values() and g.params.items() <= r.items() for r in rows)
    assert rows[0]["event"] == "START" and any(r["event"] == "TICK" for r in rows)
    previous = None
    for row in rows:
        check_diagnostics(row, previous)
        previous = row
    assert [r for r in rows if r["event"] not in ("START", "TICK")] == g.packets, "CSV/diagnostics mismatch"
    results.update(g.params, record_path=str(record), events=g.events, received_frames=len(g.packets),
                   rejected=g.rejections, graph_checks=g.checks, tx_frames=len(g.tx))
    with args.output.open("x", encoding="utf-8") as output:
        json.dump(results, output, indent=2, allow_nan=False)
        output.write("\n")
    print(f"{args.board} {args.leg}: {len(g.packets)} frames, {g.checks} graph checks, 0 TX", flush=True)


if __name__ == "__main__":
    main()
