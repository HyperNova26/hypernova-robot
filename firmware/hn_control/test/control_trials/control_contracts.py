#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Offline HYPER v1 wiring equivalence and stopped policy replacement."""
import argparse
import hashlib
import json
from pathlib import Path

from gait_assets import SCENE, validate_assets
from hn_patrol.route import STATION
from motor_loop import bridge
from wire_audit import audit
from robot_world import require
from drive_loop import BOARD, ZERO, Drive
from policy_drive import PolicyDrive, patrol_actor
from control_trials.policy_trial import FORWARD, settle, switch


def evidence(drive, rows, board):
    # IF-12 intentionally differs by board. Audit each identity independently
    # before comparing the logical motor traffic and every physics substep.
    wire = audit([r for r in rows if r["op"] != "supply"], board, "nominal")
    trace = drive.world.trace()
    require(drive.still and wire["completed"] == drive.seq and
            wire["go_active"] == wire["go_replies"] == len(trace["deliveries"]) == 12*drive.seq,
            "incomplete drive")
    # Fixed-width records include time, slot and both GO directions.
    go = trace["deliveries"].tobytes()
    q = trace["us"].astype("<i8").tobytes() + trace["q"].astype("<f8").tobytes()
    summary = dict(audit=wire, joint_samples=len(trace["q"]), go_sha256=hashlib.sha256(go).hexdigest(),
                   trajectory_sha256=hashlib.sha256(q).hexdigest())
    return summary, go, q


def stand(drive):
    for _ in range(300):
        drive.step(ZERO, 11, False, 40, 1.)
        require(not drive.halt and not drive.fault, "failed stance")
        if drive.still:
            return
    raise ValueError("missing physical standstill")


def wiring(args, board):
    rows = []
    with bridge(args.bridge, board, rows) as call:
        drive = Drive(args.root, args.data/SCENE, STATION, call)
        stand(drive)
        start = drive.world.data.qpos[0]
        for _ in range(65):
            drive.step(FORWARD, 11, False, 40, 1.)
            require(not drive.fault and not drive.halt and drive.command == FORWARD, "missing motion")
        stand(drive)
        displacement = float(drive.world.data.qpos[0] - start)
        require(displacement > .1, "no forward progress")
    summary, go, q = evidence(drive, rows, board)
    return dict(summary, displacement_m=displacement), go, q


def replacement(args):
    rows = []
    choices = iter((patrol_actor(1), patrol_actor(2)))
    with bridge(args.bridge, BOARD, rows) as call:
        drive = PolicyDrive(args.root, args.data/SCENE, STATION, call, policy=lambda mode: next(choices))
        drive.monitor_supply()
        settle(drive)
        result = switch(drive)
    require(sum(r["op"] == "boot" for r in rows) == 1 and drive.monitored, "policy reboot or lost monitor")
    summary, _, _ = evidence(drive, rows, BOARD)
    return dict(result, board=BOARD, **summary)


def run(args):
    assets = validate_assets(args.root, args.data)
    pcba, go, q = wiring(args, "PCBA")
    r7, routed, trajectory = wiring(args, "R7")
    require(go == routed, "wiring changed GO traffic")
    require(q == trajectory, "wiring changed joint motion")
    return dict(simulation_only=True, hardware_approved=False, policy_approved=False,
                scene_sha256=assets["scene_sha256"], urdf_sha256=assets["urdf_sha256"],
                wiring=dict(PCBA=pcba, R7=r7), replacement=replacement(args))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for key in ("root", "data", "bridge", "out"):
        cli.add_argument("--" + key, type=Path, required=True)
    args = cli.parse_args()
    report = run(args)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2, sort_keys=True, allow_nan=False) + "\n")
    print("PASS M38 PCBA/R7 identical GO traffic and 12-axis motion, R7 stopped policy replacement")
