# SPDX-License-Identifier: Apache-2.0
"""Offline policy conformance under R7 simulation with no ROS transport."""
import argparse
import json
from pathlib import Path

import numpy as np

from gait_assets import SCENE, validate_assets
from hn_patrol.route import STATION
from hn_policy.catalog import load_actor
from motor_loop import bridge
from robot_world import require
from drive_loop import BOARD, ZERO
from policy_drive import PolicyDrive, patrol_actor
from policy_observation import JOINTS

MS = 1_000_000
RUN = 352015
FORWARD = (.45, 0., 0.)


def step(drive, generation=0, velocity=ZERO, *, mode=1, fault=""):
    """Deterministic host clock for injection. No clock supplied by the actor."""
    now = 100_000 + drive.seq*20
    if fault == "prior_expiry":
        now += 60  # advances the host clock beyond the prior grant, keeping a fresh new sample
    seq = 5000 + drive.seq
    moving = any(velocity)
    issued, expires = (now-5, now+70) if moving else (0, 0)
    sample = dict(run_id=RUN, mode=mode, generation=generation, seq=seq, retired=not generation,
                  velocity=list(velocity) if moving else None, received_ms=now-4,
                  twist=list(velocity), issued_ms=issued, expires_ms=expires)
    command = tuple(map(float, np.asarray(velocity, np.float32)))
    intent = dict(connected=True, canceling=False, deadline_ms=now+250, generation=generation)
    row = dict(window_ns=now*MS, lease=[now, issued, expires], intent=intent, generation=generation,
               terminal=False, ttl_ms=40, source_ms=[now-1, now-2, now-5],
               limit_ms=expires, authorized=list(command), manual=generation if mode == 2 else 0,
               manual_until_ms=now+65 if mode == 2 else 0)
    if mode == 2:
        row["limit_ms"] = min(row["limit_ms"], row["manual_until_ms"])
    if fault == "stale":
        drive.report["sample_ms"] -= 20
    elif fault == "missing":
        drive.report["if12"].pop()
    elif fault == "foreign":
        sample["run_id"] += 1
    elif fault == "replay":
        sample["seq"] -= 1
    elif fault == "mode":
        sample["mode"] = 2
    elif fault == "twist":
        sample["twist"][0] += .000000001
    elif fault == "source":
        row["source_ms"][0] -= 95

    def final(receiver, send):
        if fault == "revoked":
            drive.session.revoke()
        delay = dict(expired=70, short=48, source=4).get(fault, 3)
        if fault == "reverse":
            send((now+delay)*MS, seq+1, expires, (-.45, 0., 0.))
        else:
            send((now+delay)*MS, seq, expires, velocity)

    return drive.cycle(row, command, 1., run_id=RUN, receiver=sample, commit=final,
                       finished=lambda: (now+1)*MS)


def settle(drive, gen=0):
    for _ in range(300):
        step(drive, gen)
        require(not drive.halt and not drive.fault, f"settle: {drive.evidence}")
        if drive.still:
            return
    raise AssertionError("missing standstill")


def arm(drive, generation, *, mode=1):
    installed = step(drive, generation, mode=mode)
    require(installed.get("stop_samples", 0) >= 401 and not drive.halt, f"install: {installed}")
    for _ in range(3):
        wait = step(drive, generation, mode=mode)
        require(not drive.halt and drive.still and "grant_seq" not in wait and not any(drive.command),
                "motion before fresh permission")
    return installed["actor"]


def switch(drive):
    # The same AUTO source, axes, gait request and limits across a policy change.
    order, positions = [], []
    for gen in (11, 14):
        order.append(arm(drive, gen))
        x = drive.world.data.qpos[0]
        for _ in range(65):
            result = step(drive, gen, FORWARD)
            require("grant_seq" in result and not drive.fault, f"missing motion: {result}")
        settle(drive, gen)
        positions.append(float(drive.world.data.qpos[0] - x))
    require(order == ["SteeringTrot", "OmniTrot"] and min(positions) > .1, "actor switch")
    return dict(actors=order, generations=[11, 14], mode="AUTO", steps_per_actor=65,
                displacement_m=positions, stopped=drive.still, boot_count=1)


FAULTS = dict(stale="incomplete R7 report", missing="incomplete IF-12 report", foreign="OWNER", replay="REPLAY",
              revoked="REVOKED", expired="EXPIRED", short="SHORT_LEASE", source="STALE_SOURCE",
              mode="MOTION", twist="TWIST", reverse="REVOKED", axes="AXES", raw4999="TARGET_LIMIT")


def rejection(drive, rows, case):
    if case != "axes":
        arm(drive, 11)
    if case not in ("axes", "raw4999"):
        require("grant_seq" in step(drive, 11, FORWARD), "precondition")
    accepted = 0
    for _ in range(200):
        before = len(rows)
        result = step(drive, 11, ZERO if case == "axes" else FORWARD, fault=case)
        if drive.halt:
            break
        require(case == "raw4999" and "grant_seq" in result, f"unexpected acceptance: {case}")
        accepted += 1
    require(drive.halt and result["refusal"] == FAULTS[case] and drive.command == ZERO
            and not drive.session.control.session.bound and drive.halt["brake_answered"] == 4095,
            f"missing rejection {case}: {result}")
    for _ in range(10):
        step(drive, 11)
    require(not any(r["op"] == "begin" or (r["op"] == "send" and r["tx"]) for r in rows[before:]),
            "rejected or delayed motion reached motor bus")
    if case == "raw4999":
        require(accepted > 0 and "observation_sha256" in result, "learned actor never exercised")
    return dict(reason=result["refusal"], accepted_before_rejection=accepted, begins_after_rejection=0,
                brake_answers=12, first_rejected_seq=drive.seq, evidence=result)


def run(root, data, binary):
    assets = validate_assets(root, data)
    actor = load_actor(root, root/"actor.npz")
    require(tuple(actor.joints) == JOINTS, "wrong learned observation order")
    results = {}
    for case in ("switch", *FAULTS):
        choices = iter([patrol_actor(1), patrol_actor(2)])
        if case == "axes":
            bad = patrol_actor(1)
            bad.joints = bad.joints[:-1] + (bad.joints[0],)
            choices = iter([bad])
        if case == "raw4999":
            choices = iter([actor])
        rows = []
        with bridge(binary, BOARD, rows) as call:
            d = PolicyDrive(root, data/SCENE, STATION, call, record=False, policy=lambda mode: next(choices))
            settle(d)
            results[case] = switch(d) if case == "switch" else rejection(d, rows, case)
            require(sum(r["op"] == "boot" for r in rows) == 1, "extra board boot")
    return dict(simulation_only=True, policy_approved=False, hardware_approved=False,
                board=BOARD, scene_sha256=assets["scene_sha256"], actor=actor.provenance, trials=results)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for key in ("root", "data", "bridge", "output"):
        cli.add_argument("--" + key, type=Path, required=True)
    args = cli.parse_args()
    report = run(args.root, args.data, args.bridge)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    print("PASS M35 AUTO switch, R7 negative cases:", len(FAULTS), "raw 4999:",
          report["trials"]["raw4999"]["reason"])
