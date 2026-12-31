#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Local process-level M3 simulation. No ROS bridge, hardware driver or physical output."""
import argparse
from collections import deque
from contextlib import ExitStack
import json
from pathlib import Path
import secrets
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from std_msgs.msg import String
from hn_sim_interfaces.msg import Frame, JointSample, Motion, Report, Request as Req

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "hn_motion_guard/test"))
from sim_support import require_local_domain, terminate
from test_sim_ros import Sim


def ms():
    return time.monotonic_ns() // 1_000_000


class Graph:
    def __init__(self, stack, trace, *, policy_case=None, policy_log=None):
        if (policy_case is None) != (policy_log is None) or (policy_case is not None and trace):
            raise ValueError("select either an M3 trace or an M21 policy case and log")
        self.run = secrets.randbelow(2 ** 31 - 1) + 1
        self.node = rclpy.create_node("m3_supervisor")
        stack.callback(self.node.destroy_node)
        self.generation, self.seq = 1, 0
        self.inputs = {}
        self.sent_ms = {}
        self.history = deque(maxlen=100)
        self.sensor = {}
        self.samples, self.commands, self.tx, self.decisions = [], [], [], []
        self.processes = {}
        self.logs = []
        for name in ("mcu", "walk", "device"):
            setattr(self, name, Report())
            self.node.create_subscription(Report, f"/sim/m3/{name}",
                                          lambda m, k=name: setattr(self, k, m), 10)
        self.motion = Motion()
        self.node.create_subscription(Motion, "/sim/m3/cmd_vel", self.decision, 10)
        self.node.create_subscription(JointSample, "/sim/m3/targets", self.samples.append, 10)
        self.node.create_subscription(JointSample, "/sim/m3/joint_cmd", self.commands.append, 10)
        self.node.create_subscription(Frame, "/sim/m3/tx", self.tx.append, 64)
        self.request = self.node.create_publisher(Req, "/sim/m3/request", 20)
        self.bind = self.node.create_publisher(Req, "/sim/m3/bind", 10)
        self.inject = self.node.create_publisher(String, "/sim/m3/inject", 10)

        def start(pkg, name, *args):
            if name == "fake_walk" and policy_case is not None:
                command = [sys.executable, "-B", str(Path(__file__).with_name("policy_node.py")),
                           "--run-id", str(self.run), "--case", policy_case, "--log", str(policy_log)]
            else:
                path = Path(get_package_prefix(pkg)) / "lib" / pkg / name
                command = [str(path), "--ros-args", *args]
            child = subprocess.Popen(command)
            self.processes[name] = child
            stack.callback(terminate, child)
            return child

        monitor = start("hn_motion_guard", "guard_monitor",
                        "-r", "/sw/device/fault:=/sim/m3/device_fault",
                        "-r", "/sw/device/battery:=/sim/m3/device_battery")
        self.sim = Sim(self.node, monitor, external_device=True)
        for name in ("virtual_mcu", "hn_device", "fake_walk", "motion_authority"):
            args = ["-p", f"run_id:={self.run}"]
            if trace and name == "fake_walk":
                args += ["-p", f"trace_path:={trace}"]
            start("hn_device", name, *args)
        self.wait(lambda: self.device.ready and self.sim.diag.get("stop_confirmed") == "true"
                  and self.sim.diag.get("reason") == "READY" and self.motion.seq > 0
                  and self.bind.get_subscription_count() == (3 if policy_case is not None else 2)
                  and self.request.get_subscription_count() == 1
                  and self.inject.get_subscription_count() == 1
                  and self.walk.stamp_ms and self.mcu.stamp_ms, 6)
        self.run_for(80)
        for topic in ("cmd_vel", "joint_cmd"):
            pubs = self.node.get_publishers_info_by_topic(f"/sim/m3/{topic}")
            assert [p.node_name for p in pubs] == ["motion_authority"], pubs
        assert not self.commands and not self.mcu.active and not self.walk.active

    def decision(self, msg):
        self.motion = msg
        self.decisions.append(msg)
        if not msg.active:
            assert msg.twist.linear.x == msg.twist.linear.y == msg.twist.angular.z == 0

    def state(self):
        return {k: (r.generation, r.active, r.reason, r.accepted, r.applied, r.rejected)
                for k, r in (("device", self.device), ("mcu", self.mcu), ("walk", self.walk))} | {
            "decision": (self.motion.generation, self.motion.reason),
            "m1": (self.sim.diag.get("reason"), self.sim.diag.get("hold_cause")),
            "samples": len(self.samples), "approved": len(self.commands)}

    def record(self, event, **values):
        self.logs.append(dict(event=event, time_ms=ms(), **self.state(), **values))
        print(f"  {event}  {self.motion.reason} / {self.device.reason} / {self.mcu.reason}", flush=True)

    def req(self, kind, vx=0., pressed=False, generation=None):
        self.seq += 1
        r = Req(run_id=self.run, generation=generation or self.generation, seq=self.seq,
                issued_ms=ms(), kind=kind, deadman=pressed)
        r.twist.linear.x = vx
        return r

    def step(self):
        for key, process in self.processes.items():
            assert process.poll() is None, f"{key} exited {process.returncode}"
        deadline = time.monotonic() + .02
        self.sim.tick(**self.sensor)
        for kind, args in self.inputs.items():
            request = self.req(kind, *args)
            self.request.publish(request)
            self.sent_ms[kind] = request.issued_ms
        while (remaining := deadline - time.monotonic()) > 0:
            rclpy.spin_once(self.node, timeout_sec=remaining)
        # Preserve the last two seconds even when a precondition fails before
        # fault injection. All stamps except the SIM clock are host monotonic.
        self.history.append(dict(time_ms=ms(), sim_ns=self.sim.ns, **self.state(),
                                 inputs_ms=self.sent_ms.copy(), assessed_ms=self.sim.diag.get("assessed_steady_ms"),
                                 reports_ms=[r.stamp_ms for r in (self.device, self.mcu, self.walk)],
                                 grant=[self.motion.seq, self.motion.issued_ms, self.motion.expires_ms]))

    def wait(self, condition, timeout=2.0):
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() >= deadline:
                raise AssertionError(f"timeout {self.state()}")
            self.step()

    def run_for(self, duration_ms):
        until = ms() + duration_ms
        self.wait(lambda: ms() >= until, 1 + duration_ms / 1000)

    def stop_process(self, name):
        child = self.processes.pop(name)
        child.kill()  # Only a process spawned by this test. No graceful stop/last message.
        child.wait(timeout=2)

    def rebind(self):
        self.inputs.clear()
        self.generation += 1
        self.bind.publish(self.req(Req.ACQUIRE_AUTO))
        self.wait(lambda: self.device.ready and self.device.generation == self.generation and
                  self.mcu.generation == self.generation and self.mcu.reason == "BOUND")
        self.run_for(60)

    def auto(self):
        self.request.publish(self.req(Req.ACQUIRE_AUTO))
        self.inputs = {Req.APP: (), Req.PERMIT: (), Req.NAV: (.5,)}
        self.wait(lambda: self.motion.active and self.walk.active and self.mcu.active and
                  self.device.applied and self.device.generation == self.generation)
        assert self.walk.twist.linear.x == .5 and self.motion.mode == Motion.AUTO

    def stopped(self):
        return not self.walk.active and not self.device.active and not self.mcu.active


def ownership(g):
    g.inputs = {Req.APP: (), Req.PERMIT: (), Req.NAV: (.5,), Req.TELEOP: (-.2, True)}
    g.run_for(120)
    assert not g.commands and not g.samples and g.stopped()
    g.record("no grant")
    g.auto()
    g.sensor["vx"] = .15  # Synthetic odometry continues moving through the STOP.
    g.request.publish(g.req(Req.ACQUIRE_TELEOP, generation=2))
    g.inputs[Req.TELEOP] = (-.2, True)
    g.run_for(220)
    assert g.mcu.active and g.walk.twist.linear.x == .5
    assert all(m.mode == Motion.AUTO and m.twist.linear.x == .5 for m in g.decisions if m.active)
    g.record("auto wins competition")
    before = len(g.tx)
    g.request.publish(g.req(Req.STOP))
    g.wait(lambda: g.stopped() and g.motion.reason == "STOP" and g.mcu.reason == "STOP")
    assert any(f.id == 0x080 for f in g.tx[before:]), "missing IF-12 STOP"
    g.record("stop preempts inputs")
    g.request.publish(g.req(Req.ACQUIRE_AUTO))
    g.run_for(120)
    assert g.stopped()
    g.rebind()
    g.inject.publish(String(data="replay"))
    g.wait(lambda: g.mcu.reason == "SESSION")
    assert not g.mcu.applied and not g.mcu.active
    g.record("old IF-12 rejected")
    assert g.sim.diag["stop_confirmed"] == "false"
    g.request.publish(g.req(Req.ACQUIRE_TELEOP))
    g.run_for(100)
    assert g.stopped() and g.motion.mode == Motion.NONE and g.motion.generation == 1
    g.sensor.clear()
    g.run_for(300)
    assert g.sim.diag["stop_confirmed"] == "false"
    g.wait(lambda: g.sim.diag.get("stop_confirmed") == "true")
    g.run_for(60)
    assert g.motion.mode == Motion.NONE, "previous request survived the interlock"
    g.record("handoff waits for measured stop and a new request")
    g.request.publish(g.req(Req.ACQUIRE_TELEOP))
    g.inputs = {Req.APP: (), Req.TELEOP: (-.2, True), Req.NAV: (.5,)}
    g.run_for(100)
    assert g.stopped() and g.motion.reason == "WAIT_RELEASE"
    g.inputs[Req.TELEOP] = (0., False)
    g.run_for(80)
    g.inputs[Req.TELEOP] = (-.2, True)
    g.wait(lambda: g.mcu.active and g.walk.active and g.walk.twist.linear.x == -.2)
    g.record("new teleop press")
    before = len(g.tx)
    g.inputs[Req.TELEOP] = (0., False)
    g.wait(lambda: g.stopped() and g.motion.reason == "DEADMAN_RELEASED" and g.mcu.reason == "STOP")
    assert any(f.id == 0x080 for f in g.tx[before:]), "release failed to send STOP"
    g.record("release stops teleop")


def pending_app(g):
    g.request.publish(g.req(Req.ACQUIRE_TELEOP))
    app = g.req(Req.APP)
    g.request.publish(app)
    g.request.publish(g.req(Req.TELEOP, 0., False))
    g.wait(lambda: g.motion.reason == "WAIT_TELEOP")
    g.wait(lambda: g.motion.reason == "APP_EXPIRED" and g.motion.mode == Motion.NONE, 2.5)
    assert g.motion.issued_ms >= app.issued_ms + 1500
    g.inputs = {Req.APP: (), Req.TELEOP: (-.2, True)}
    g.run_for(160)
    assert g.stopped() and not g.samples and not g.commands
    assert not any(d.active for d in g.decisions)
    assert not any(0x120 <= f.id <= 0x123 for f in g.tx)
    assert g.motion.mode == Motion.NONE
    g.record("pending ownership retired before first output")


def failure(g, case):
    g.auto()
    g.run_for(100)
    assert g.device.active and g.mcu.active and g.walk.active
    start = ms()
    if case in ("motion_authority", "hn_device", "fake_walk"):
        g.stop_process(case)
        if case == "motion_authority":
            g.wait(lambda: g.stopped() and g.walk.reason == "EXPIRED")
        elif case == "hn_device":
            g.wait(lambda: not g.mcu.active and g.mcu.reason == "EXPIRED" and not g.walk.active)
        else:
            g.wait(lambda: not g.mcu.active and not g.device.active and not g.motion.active)
    elif case in ("permit", "app", "nav"):
        kind = {"permit": Req.PERMIT, "app": Req.APP, "nav": Req.NAV}[case]
        previous = g.inputs.pop(kind)
        expires = g.sent_ms[kind] + {"permit": 300, "app": 1500, "nav": 200}[case]
        g.record("input disabled", stream=case, last_issued_ms=g.sent_ms[kind], expires_ms=expires)
        g.wait(lambda: g.stopped() and not g.motion.active, 2.5)
        # Independent downstream deadlines may win the last few milliseconds.
        assert g.motion.reason in (case.upper() + "_EXPIRED", "DEVICE_LOST", "POLICY_EXPIRED")
        assert ms() - start >= {"permit": 240, "app": 1440, "nav": 140}[case], (ms() - start, g.state())
        assert all(m.expires_ms <= expires for m in g.decisions if m.active), "grant outlived input"
        g.inputs[kind] = previous
    elif case == "clock":
        g.sensor["paused"] = True
        g.wait(lambda: g.stopped() and not g.motion.active)
        g.inject.publish(String(data="estop"))
        g.wait(lambda: g.sim.diag.get("estop_latched") == "true")
    elif case == "localization":
        g.sensor["localization"] = False
        g.wait(lambda: g.stopped() and g.sim.diag.get("held") == "true")
        g.sensor.clear()
    elif case in ("localization_jump", "invalid_feedback"):
        before = len(g.tx)
        if case == "localization_jump":
            g.sensor["lidar_offset"] = 10.
            g.wait(lambda: g.sim.diag.get("hold_cause") == "LOCALIZATION_MISMATCH")
            g.sensor.clear()
        else:
            g.inject.publish(String(data=case))
            g.wait(lambda: g.device.reason == "INVALID_FEEDBACK:FL_hip_joint")
        g.wait(lambda: g.stopped() and not g.motion.active and g.mcu.reason == "STOP")
        assert not g.device.ready
        assert any(f.id == 0x080 for f in g.tx[before:]), "missing IF-12 STOP"
    elif case in ("writer", "tx_writer"):
        kind, topic = (Motion, "cmd_vel") if case == "writer" else (Frame, "tx")
        rogue = g.node.create_publisher(kind, f"/sim/m3/{topic}", 1)
        g.wait(lambda: g.stopped() and not g.motion.active)
        g.node.destroy_publisher(rogue)
    else:
        rejected = g.mcu.rejected
        g.inject.publish(String(data=case))
        g.wait(lambda: g.stopped() and not g.motion.active)
        if case == "estop":
            g.wait(lambda: g.sim.diag.get("estop_latched") == "true")
        elif case in ("corrupt", "drop_part", "duplicate", "reverse"):
            assert g.mcu.rejected > rejected, g.state()
        g.inject.publish(String(data="clear"))
    g.record(case, observed_ms=ms() - start)
    last = g.mcu.applied
    g.run_for(320 if case in ("invalid_feedback", "localization_jump") else 180)
    assert not g.mcu.active and g.mcu.applied == last
    if case in ("invalid_feedback", "localization_jump"):
        stop = next(i for i, f in enumerate(g.tx[before:], before) if f.id == 0x080)
        assert not any(0x120 <= f.id <= 0x123 for f in g.tx[stop + 1:])
        assert not g.device.ready and not g.motion.active
    if case != "fake_walk":
        assert not g.walk.active


def blocked_downlink(g):
    # Healthy STATUS and all 12 joints, but no CMD reaches the MCU, even at startup.
    g.inject.publish(String(data="drop_commands"))
    g.run_for(80)
    g.request.publish(g.req(Req.ACQUIRE_AUTO))
    g.inputs = {Req.APP: (), Req.PERMIT: (), Req.NAV: (.5,)}
    g.wait(lambda: g.device.reason == "ACK_TIMEOUT" and not g.motion.active and g.stopped())
    assert g.commands and any(f.id == 0x123 for f in g.tx)
    assert not g.mcu.accepted and not g.mcu.applied, g.state()
    g.inject.publish(String(data="clear"))
    g.run_for(160)
    assert g.stopped() and not g.mcu.applied
    g.record("downlink lost before first application")


def unauthorized(g):
    # A well-formed target with no independent grant must not create any CMD.
    rogue = g.node.create_publisher(JointSample, "/sim/m3/joint_cmd", 1)
    g.wait(lambda: rogue.get_subscription_count() >= 2)
    msg = JointSample()
    msg.grant = Motion(run_id=g.run, generation=1, seq=1, mode=Motion.AUTO, active=True)
    msg.grant.issued_ms = msg.sampled_ms = ms()
    msg.grant.expires_ms = msg.sampled_ms + 80
    msg.command.mode = msg.command.MODE_ACTIVE
    t = msg.command.targets
    t.name = [f"{leg}_{axis}_joint" for leg in ("FL", "FR", "RL", "RR")
              for axis in ("hip", "thigh", "calf")]
    t.position = [.1, .8, -1.5, -.1, .8, -1.5, .1, 1., -1.5, -.1, 1., -1.5]
    t.velocity = t.effort = [0.] * 12
    t.kp, t.kd = [25.] * 12, [.5] * 12
    rogue.publish(msg)
    g.wait(lambda: g.device.reason == "WRITER")
    g.run_for(100)
    assert not any(0x120 <= f.id <= 0x123 for f in g.tx)
    assert g.stopped() and not g.mcu.accepted and not g.mcu.applied
    g.record("unsolicited joint publisher rejected")


def trace_limits(g):
    g.request.publish(g.req(Req.ACQUIRE_AUTO))
    g.inputs = {Req.APP: (), Req.PERMIT: (), Req.NAV: (.5,)}
    g.wait(lambda: g.motion.reason == "TARGET_LIMIT" and g.stopped())
    assert len(g.samples) == 6 and len(g.commands) == 5, g.state()
    assert g.mcu.applied and g.mcu.applied < g.samples[-1].grant.seq
    assert all(m.grant.seq < g.samples[-1].grant.seq for m in g.commands)
    g.record("first raw limit violation rejected")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("case")
    parser.add_argument("--trace", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    require_local_domain()
    rclpy.init(args=[])
    g = None
    try:
        with ExitStack() as stack:
            g = Graph(stack, args.trace)
            if args.case == "ownership":
                ownership(g)
            elif args.case == "pending_app":
                pending_app(g)
            elif args.case == "unauthorized":
                unauthorized(g)
            elif args.case == "downlink":
                blocked_downlink(g)
            elif args.case == "physics":
                trace_limits(g)
            else:
                failure(g, args.case)
            args.output.write_text(json.dumps(g.logs, indent=2) + "\n", encoding="utf-8")
    except Exception as exc:
        if g is not None:
            g.record("FAILED", error=repr(exc), history=list(g.history))
            args.output.write_text(json.dumps(g.logs, indent=2) + "\n", encoding="utf-8")
        raise
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
