#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M21 SIM fixtures behind the M3 proposal topic. No approval or device publisher."""
import argparse
import hashlib
from io import BytesIO
import json
import math
import os
from pathlib import Path
import signal
import sys
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from hn_sim_interfaces.msg import JointSample, Motion, Report, Request
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from hn_policy.catalog import load_actor
from hn_policy.session import HEALTH_MS, KD, KP, NOMINAL, SLOTS, Permit, Refused, Session, clock_ms

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "hn_motion_guard/test"))
from sim_support import require_local_domain


class Fixture:
    """Two known poses and one-shot failures."""
    hardware_revision, kp, kd = "v1", KP, KD

    def __init__(self, offset, case):
        self.joints = SLOTS[::-1] if offset else SLOTS
        self.offset = offset
        self.case = case

    def reset(self):
        self.steps = 0

    def act(self, state):
        if state["body_speed_mps"] < 0 or not np.isfinite(state["command"]).all():
            raise ValueError("invalid observation")
        q = np.array(NOMINAL, dtype=np.float32)
        self.steps += 1
        if self.steps == 13:
            if self.case == "error":
                raise RuntimeError("injected inference failure")
            if self.case == "delay":
                time.sleep(.140)
            if self.case == "missing":
                return q[:-1]
            if self.case == "nan":
                q[-1] = np.nan
            if self.case == "limit":
                q[0:2] = (.300, .906)
        if self.offset:
            q[0] = .110
            return q[::-1]
        return q


def recorded_inputs():
    """Preload verified 4999 weights and the M21 flat-SIM observations before discovery."""
    root = Path(os.environ["HN_M21_ASSETS"])
    actor = load_actor(root, root / "actor-4999.npz")
    report = json.loads((root / "physics.json").read_text())
    data = (root / "physics.npz").read_bytes()
    if (report["passed"] is not True or report["simulation_only"] is not True
            or report["provenance"] != actor.provenance
            or hashlib.sha256(data).hexdigest() != report["trace_sha256"]):
        raise ValueError("M21 physics recording or policy changed")
    with np.load(BytesIO(data), allow_pickle=False) as archive:
        # Do not use the reference actions as inputs to the actor.
        sensors = {key: archive[key] for key in ("base_lin_vel_b", "base_ang_vel_b", "projected_gravity_b",
                                                "joint_pos", "joint_vel", "base_pos_z", "height_scan")}
        commands = archive["command"]
    return actor, sensors, commands


class PolicyNode(Node):
    def __init__(self, args, log):
        # Keep the existing sole-writer identity and the same /sim/m3 boundary.
        super().__init__("fake_walk", enable_rosout=False, start_parameter_services=False)
        self.case, self.log = args.case, log
        self.session = Session(args.run_id)
        self.status = Report(run_id=args.run_id, reason="IDLE")
        self.observed_ms = 0
        self.after_ms = clock_ms()
        self.pending = 1
        self.policy = "4999" if self.case == "recorded" else "stand"
        self.recorded = recorded_inputs() if self.case == "recorded" else None
        self.writers = {}
        self.reports = self.create_publisher(Report, "/sim/m3/walk", 1)
        self.targets = self.create_publisher(JointSample, "/sim/m3/targets", 1)
        self.create_subscription(DiagnosticArray, "/sim/guard/diagnostics", self.health, 1)
        self.create_subscription(Request, "/sim/m3/bind", self.bind, 10)
        self.create_subscription(Motion, "/sim/m3/cmd_vel", self.receive, 1)
        self.create_timer(.010, self.heartbeat)

    def writer(self, topic, name):
        endpoints = self.get_publishers_info_by_topic(topic)
        if len(endpoints) != 1 or (endpoints[0].node_namespace, endpoints[0].node_name) != ("/", name):
            return False
        gid = bytes(endpoints[0].endpoint_gid)
        return bool(gid) and self.writers.setdefault(topic, gid) == gid

    def record(self, event, reason, motion=None, **fields):
        if motion is not None:
            fields.update(issued_ms=motion.issued_ms, expires_ms=motion.expires_ms)
            if self.recorded and event in ("sample", "fault"):
                fields["reference_step"] = self.status.accepted - int(event == "sample")
        row = dict(event=event, time_ms=clock_ms(), case=self.case, run_id=self.status.run_id,
                   generation=self.session.generation, seq=motion.seq if motion else self.status.seq,
                   policy=self.policy, reason=reason, **fields)
        print(json.dumps(row, allow_nan=False), file=self.log, flush=True)

    def close_policy(self, reason, motion=None, *, fault=True):
        self.session.revoke()
        self.status.active = self.status.ready = False
        self.status.twist = Twist()
        self.status.reason = reason
        self.status.rejected += int(fault)
        self.record("fault" if fault else "revoked", reason, motion)

    def bind(self, request):
        # A bind is a request only. A later M1 observation must confirm a stop.
        if (self.case == "switch" and not self.session.bound and request.run_id == self.session.run_id
                and request.kind == Request.ACQUIRE_AUTO and request.generation == 2
                and self.session.generation == 1 and request.seq
                and 0 <= clock_ms() - request.issued_ms < 200
                and self.writer("/sim/m3/bind", "m3_supervisor")):
            self.pending = request.generation
            self.after_ms = max(self.after_ms, request.issued_ms)

    def invalid_health(self):
        # Retain the last accepted timestamp. A queued older READY diagnostic
        # cannot mask invalid evidence or satisfy a pending installation.
        self.after_ms = max(self.after_ms, clock_ms())
        if self.session.bound:
            self.close_policy("OBSERVATION")

    def health(self, diag):
        if len(diag.status) != 1 or not self.writer("/sim/guard/diagnostics", "hn_motion_guard"):
            return self.invalid_health()
        s = diag.status[0]
        fields = {kv.key: kv.value for kv in s.values}
        try:
            stamp = int(fields["assessed_steady_ms"])
            speed = float(fields["body_speed_mps"])
        except (KeyError, ValueError):
            return self.invalid_health()
        if (s.name != "hn_motion_guard/M1" or s.hardware_id != "SIM" or s.level != s.OK
                or s.message != "READY" or stamp < self.observed_ms or not math.isfinite(speed)
                or len(fields) != len(s.values) or speed < 0 or fields.get("stop_confirmed") not in ("true", "false")
                or not 0 <= clock_ms() - stamp < HEALTH_MS):
            return self.invalid_health()
        self.observed_ms, self.speed = stamp, speed
        if self.pending and stamp > self.after_ms and fields["stop_confirmed"] == "true":
            try:
                actor = self.recorded[0] if self.recorded else Fixture(self.pending == 2, self.case)
                self.session.install(actor, self.pending, stopped=True, assessed_ms=stamp)
            except Refused as exc:
                if str(exc) != "STOP_UNCONFIRMED":
                    raise
                return
            if self.pending == 2:
                self.policy = "offset"
            self.status.generation = self.pending
            self.pending = None
            self.status.ready = True
            self.record("installed", "STOP_CONFIRMED", assessed_ms=stamp)

    def heartbeat(self):
        if self.session.bound:
            try:
                if self.session.tick() - self.observed_ms >= HEALTH_MS:
                    self.invalid_health()
            except Refused as exc:
                self.close_policy(str(exc))
        self.status.stamp_ms = clock_ms()
        self.reports.publish(self.status)

    def receive(self, motion):
        if not self.session.bound:
            return
        if motion.run_id != self.session.run_id or not self.writer("/sim/m3/cmd_vel", "motion_authority"):
            return self.close_policy("WRITER", motion)
        if motion.generation < self.session.generation:
            return  # Earlier idle decisions continue until a fresh acquisition.
        if not motion.active:
            if motion.mode == Motion.NONE or self.status.active:
                self.close_policy("IDLE", motion, fault=False)
            return
        t = motion.twist
        if t.linear.z != 0 or t.angular.x != 0 or t.angular.y != 0:
            return self.close_policy("MOTION", motion)
        grant = Permit(motion.run_id, motion.generation, motion.seq, motion.issued_ms, motion.expires_ms,
                       motion.mode, (t.linear.x, t.linear.y, t.angular.z))
        state = {"body_speed_mps": self.speed}
        if self.recorded:
            _, sensors, commands = self.recorded
            step = self.status.accepted
            if step >= len(commands) or not np.array_equal(grant.command, commands[step]):
                return self.close_policy("TRACE_MISMATCH", motion)
            state = {key: values[step] for key, values in sensors.items()}
        try:
            proposal = self.session.infer(grant, observed_ms=self.observed_ms, state=state)
            sample = JointSample(grant=motion, sampled_ms=proposal.sampled_ms)
            sample.command.mode = sample.command.MODE_ACTIVE
            target = sample.command.targets
            target.name = list(SLOTS)
            target.position = list(proposal.position)
            target.velocity = [0.] * 12
            target.effort = [0.] * 12
            target.kp, target.kd = [float(KP)] * 12, [float(KD)] * 12
            self.session.tick()
        except Refused as exc:
            return self.close_policy(str(exc), motion)
        self.targets.publish(sample)
        self.status.active = True
        self.status.seq = motion.seq
        self.status.accepted += 1
        self.status.twist = motion.twist
        self.status.reason = "ACTIVE"
        self.record("sample", "PROPOSED", motion, position=proposal.position, observed_ms=self.observed_ms,
                    sampled_ms=proposal.sampled_ms)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-id", type=int, required=True)
    parser.add_argument("--log", type=Path, required=True)
    parser.add_argument("--case", choices=("switch", "missing", "nan", "limit", "delay", "error", "killed", "recorded"),
                        required=True)
    args = parser.parse_args()
    require_local_domain()
    if os.getenv("RMW_IMPLEMENTATION") != "rmw_fastrtps_cpp" or os.getenv("RMW_FASTRTPS_PUBLICATION_MODE") != "SYNCHRONOUS":
        raise SystemExit("M21 requires synchronous Fast DDS")
    stopping = False

    def stop(signum, frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    with args.log.open("x", encoding="utf-8") as log:
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = PolicyNode(args, log)
        try:
            while not stopping:
                rclpy.spin_once(node, timeout_sec=.02)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
