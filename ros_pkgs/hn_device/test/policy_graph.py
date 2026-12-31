#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M21. Exercise SIM policy changes and failures through the existing M3 authority and MCU."""
import argparse
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import struct

import numpy as np

from graph import Frame, Graph, Motion, Req, String, ms, rclpy, require_local_domain


FAULTS = dict(missing="AXES", nan="NONFINITE", limit="TARGET_LIMIT", delay="EXPIRED",
              error="INFERENCE", recorded="TARGET_LIMIT")
LEGS, JOINTS = ("FL", "FR", "RL", "RR"), ("hip", "thigh", "calf")
SLOTS = [f"{leg}_{joint}_joint" for leg in LEGS for joint in JOINTS]


def check(ok, reason):
    if not ok:
        raise AssertionError(reason)


def events(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]


class Feedback:
    """Match one STATUS application number to all four FB fragments from the same MCU report."""
    def __init__(self, graph):
        self.run = graph.run
        self.status = None
        self.applied = {}
        graph.node.create_subscription(Frame, "/sim/m3/rx", self.receive, 64)

    def receive(self, f):
        if f.id != 0x110 and not 0x130 <= f.id <= 0x133:
            return
        data = bytes(f.data)
        host, mcu, generation, seq = struct.unpack_from("<IIII", data, 8)
        check(f.len == 64 and host == mcu == self.run, "wrong feedback identity")
        if f.id == 0x110:
            self.status = generation, seq, struct.unpack_from("<I", data, 34)[0]
            self.angles = []
        elif self.status and self.status[:2] == (generation, seq) and self.status[2]:
            check(data[60] == 7 and data[24] == f.id - 0x130 == len(self.angles) // 3,
                  "incomplete or out-of-order MCU measurements")
            self.angles.extend(struct.unpack_from("<h8xh8xh", data, 30))
            if len(self.angles) == len(SLOTS):
                q = tuple(self.angles)
                prior = self.applied.setdefault((generation, self.status[2]), q)
                check(q == prior, "feedback changed without an application")


def positions(sample):
    t = sample.command.targets
    check(sorted(t.name) == sorted(SLOTS) and len(t.position) == len(SLOTS), "invalid proposal layout")
    return [t.position[t.name.index(name)] for name in SLOTS]


def milliradians(q):
    # IF-12 uses C++ std::round, including ties away from zero.
    return tuple(int(math.copysign(math.floor(abs(x) * 1000 + .5), x)) for x in q)


def recorded_positions():
    names = [f"{leg}_{joint}_joint" for joint in JOINTS for leg in LEGS]
    with np.load(Path(os.environ["HN_M21_ASSETS"]) / "physics.npz", allow_pickle=False) as trace:
        reference = trace["reference"]
        check(reference.shape == (200, 12) and np.array_equal(reference, trace["adapter"]),
              "inconsistent 4999 reference trace")
        return reference[:, [names.index(name) for name in SLOTS]]


def request_stop(g):
    before = len(g.tx)
    g.request.publish(g.req(Req.STOP))
    g.wait(lambda: g.stopped() and g.motion.reason == "STOP" and g.mcu.reason == "STOP"
           and any(f.id == 0x080 for f in g.tx[before:]))
    g.record("STOP reached the simulated MCU")


def switch(g, log):
    g.sensor["vx"] = .15
    g.wait(lambda: g.sim.diag.get("stop_confirmed") == "false")
    request_stop(g)
    boundary = len(g.commands)
    g.rebind()
    g.inject.publish(String(data="replay"))
    g.wait(lambda: g.mcu.reason == "SESSION")
    check(not g.mcu.applied and not g.mcu.active, "previous generation replayed")
    g.request.publish(g.req(Req.ACQUIRE_AUTO))
    g.run_for(120)
    check(g.stopped() and g.motion.mode == Motion.NONE and g.motion.generation == 1
          and g.sim.diag.get("stop_confirmed") == "false", "early request bypassed measured stop")
    check(not any(e["event"] == "installed" and e["generation"] == 2 for e in events(log)),
          "second policy loaded while odometry still indicated motion")
    g.record("old IF-12 rejected and replacement waiting for measured stop")
    g.sensor.clear()
    g.run_for(300)
    check(g.sim.diag.get("stop_confirmed") == "false"
          and not any(e["event"] == "installed" and e["generation"] == 2 for e in events(log)),
          "policy changed before the full stop dwell")
    g.wait(lambda: g.sim.diag.get("stop_confirmed") == "true")
    g.wait(lambda: any(e["event"] == "installed" and e["generation"] == 2 for e in events(log)))
    g.run_for(80)
    check(g.stopped() and g.motion.mode == Motion.NONE and not g.mcu.applied
          and len(g.commands) == boundary, "old request survived the switch")
    g.record("new policy waiting for fresh AUTO request")
    g.auto()
    g.run_for(120)
    check(g.mcu.active and g.mcu.generation == 2 and g.motion.generation == 2, "new policy inactive")
    request_stop(g)


def failure(g, case):
    if case == "killed":
        g.stop_process("fake_walk")
        g.record("policy process killed")
    # Leave all upstream requests enabled. Only the policy stream fails.
    g.wait(lambda: not (g.motion.active or g.mcu.active or g.device.active)
           and g.motion.mode == Motion.NONE and not g.device.ready)
    check(g.motion.reason in ("POLICY_EXPIRED", "DEVICE_LOST"), "unrelated stop reason")
    g.record("downstream authority revoked")
    g.request.publish(g.req(Req.ACQUIRE_AUTO))


def audit(g, feedback, log, case):
    rows = events(log)
    check(all(row["run_id"] == g.run and row["case"] == case for row in rows), "foreign policy record")
    installed = [(row["generation"], row["policy"]) for row in rows if row["event"] == "installed"]
    expected = [(1, "stand"), (2, "offset")] if case == "switch" else [(1, "stand")]
    if case == "recorded":
        expected = [(1, "4999")]
    check(installed == expected, "missing or unexpected policy install")
    faults = [row for row in rows if row["event"] == "fault"]
    samples = [row for row in rows if row["event"] == "sample"]
    if case in FAULTS:
        count = 5 if case == "recorded" else 12
        check(len(faults) == 1 and faults[0]["reason"] == FAULTS[case] and len(samples) == count,
              f"expected fault did not follow {count} normal samples")
        fault = faults[0]
        check(samples[-1]["seq"] < fault["seq"], "published a failed or later proposal")
        if case == "delay":
            check(fault["time_ms"] >= fault["expires_ms"], "late inference did not cross its deadline")
    else:
        check(not faults, "unexpected inference failure")
    decisions = {m.seq: m for m in g.decisions if m.active}
    proposals = {s.grant.seq: s for s in g.samples}
    approved = {s.grant.seq: s for s in g.commands}
    check(len(proposals) == len(g.samples) and len(approved) == len(g.commands), "grant reused")
    check([e["seq"] for e in samples] == list(proposals), "policy and publisher records disagree")
    reference = recorded_positions() if case == "recorded" else None
    for step, e in enumerate(samples):
        sample = proposals[e["seq"]]
        m = sample.grant
        check(decisions.get(m.seq) == m and m.run_id == g.run and m.generation == e["generation"]
              and m.issued_ms == e["issued_ms"] <= sample.sampled_ms < e["expires_ms"] == m.expires_ms
              and sample.sampled_ms == e["sampled_ms"] and positions(sample) == e["position"]
              and dict(expected).get(m.generation) == e["policy"], "proposal escaped its grant")
        if reference is not None:
            check(np.array_equal(e["position"], reference[step]), "different recorded 4999 target")
    check(all(proposals.get(seq) == item for seq, item in approved.items()), "foreign approval")
    if case == "recorded":
        check(approved == proposals and [r["reference_step"] for r in samples + faults] == list(range(6)),
              "wrong 4999 trace order or missing approval")
        rejected = decisions[fault["seq"]]
        check(rejected.generation == fault["generation"] == 1 and fault["policy"] == "4999"
              and rejected.issued_ms == fault["issued_ms"] and rejected.expires_ms == fault["expires_ms"],
              "incorrect 4999 rejection grant")
    for generation, policy in expected:
        hips = [q[0] for (gen, seq), q in feedback.applied.items() if gen == generation]
        check(hips and (policy == "4999" or set(hips) == {100 if policy == "stand" else 110}),
              "missing MCU feedback or wrong hip output")
    for (generation, seq), q in feedback.applied.items():
        check(seq in approved and approved[seq].grant.generation == generation, "unapproved application")
        check(milliradians(positions(approved[seq])) == q, "applied a different pose")
    stops = []
    for frame in g.tx:
        generation, seq = struct.unpack_from("<II", bytes(frame.data), 16)
        if frame.id == 0x080:
            stops.append(generation)
        if 0x120 <= frame.id <= 0x123:
            check(generation not in stops and seq in approved and approved[seq].grant.generation == generation,
                  "command after STOP or without approval")
    check(stops == [gen for gen, _ in expected], "missing IF-12 STOP")
    return dict(installed=installed, faults=faults, proposals=len(proposals), approved=len(approved),
                approved_sequences=list(approved), stops=stops,
                applications=[dict(generation=gen, seq=seq, hip_mrad=q[0], positions_mrad=q)
                              for (gen, seq), q in feedback.applied.items()])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("case", choices=("switch", *FAULTS, "killed"))
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    require_local_domain()
    check(__debug__, "optimized Python disables M3 assertions")
    check(os.getenv("RMW_IMPLEMENTATION") == "rmw_fastrtps_cpp"
          and os.getenv("RMW_FASTRTPS_PUBLICATION_MODE") == "SYNCHRONOUS", "use tools/fastdds_sim.sh")
    args.output.mkdir(parents=True, exist_ok=True)
    log, result = args.output / "policy.jsonl", args.output / "result.json"
    check(not log.exists() and not result.exists(), "use a fresh recording directory")
    report = dict(case=args.case, passed=False, domain=int(os.environ["ROS_DOMAIN_ID"]),
                  hardware_approved=False, policy_approved=False)
    g = None
    rclpy.init(args=[])
    try:
        with ExitStack() as stack:
            g = Graph(stack, None, policy_case=args.case, policy_log=log)
            report["run_id"] = g.run
            feedback = Feedback(g)
            g.wait(lambda: g.node.count_publishers("/sim/m3/targets") == 1 and log.exists()
                   and any(e["event"] == "installed" for e in events(log)))
            g.run_for(100)
            g.auto()
            g.wait(lambda: bool(feedback.applied))
            g.record("first policy reached MCU feedback")
            if args.case == "switch":
                switch(g, log)
            else:
                failure(g, args.case)
            start, last, cutoff = ms(), g.mcu.applied, len(g.decisions)
            g.run_for(320)
            check(not (g.motion.active or g.device.active or g.mcu.active) and g.mcu.applied == last
                  and g.decisions[cutoff:] and not any(d.active for d in g.decisions[cutoff:])
                  and (args.case == "killed" or not g.walk.active), "spontaneous restart")
            g.record("no automatic restart", observed_ms=ms() - start)
            report.update(audit(g, feedback, log, args.case))
            report["passed"] = True
    except Exception as exc:
        report.update(passed=False, error=repr(exc))
        raise
    finally:
        rclpy.shutdown()
        if g is not None:
            report.update(events=g.logs, history=list(g.history))
        result.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
