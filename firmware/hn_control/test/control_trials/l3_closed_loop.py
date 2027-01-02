#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Drive the L3 SIM controller from current MuJoCo responses without a capture."""
import argparse
import json
from pathlib import Path

import numpy as np

from gait_assets import SCENE, validate_assets
from hn_patrol.route import STATION
from hn_policy.session import NOMINAL
from motor_loop import bridge
from robot_world import START, require
from policy_drive import PolicyDrive, patrol_actor
from control_trials.policy_trial import FORWARD, arm, rejection, settle, step, switch
from control_trials.control_contracts import evidence
from if12_feedback import L3_SIM, decode_feedback


def startup(binary):
    with bridge(binary, "L3_SIM", []) as call:
        require(call("boot", START-2000)["ok"] and not call("report", START-2000)["valid"]
                and call("supply", START)["ok"], "boot")
        # The command is in range and well formed. Only the startup pose
        # requirement in the MCU can stop this change before the first TX.
        target = (NOMINAL[0]+.01, *NOMINAL[1:])
        denied = call("begin", START, 1, START, START+40000, *target)
        require(not denied["ok"] and denied["stop"] == 5 and not denied["confirmed"]
                and not call("send", START)["tx"], "unmeasured movement at boot")


def local_stop(binary, args, scenario):
    rows = []
    with bridge(binary, "L3_SIM", rows) as call:
        drive = PolicyDrive(args.root, args.data/SCENE, STATION, call)
        drive.monitor_supply()
        settle(drive)
        arm(drive, 11)
        for _ in range(10):
            require("grant_seq" in step(drive, 11, FORWARD), "walking precondition")
        previous = drive.seq
        before = len(rows)
        if scenario == "target":
            drive.session.actor.act = lambda state: np.full(12, 100.)
        receipt = step(drive, 11, FORWARD, fault="prior_expiry" if scenario == "watchdog" else "")
        reason = "EXPIRED" if scenario == "watchdog" else "TARGET_LIMIT"
        require(receipt.get("veto") == dict(stage=scenario, reason=reason) and "grant_seq" not in receipt
                and "commit_ns" not in receipt and not any(drive.command), "veto bypass")
        for _ in range(260):
            step(drive, 11)
        require(not any(r["op"] == "begin" for r in rows[before:]) and drive.final_veto_stop_confirmed()
                and drive.halt["confirmed"] == previous and not drive.still, "unverified local stop")
        return dict(reason=reason, confirmed=previous, local_steps=drive.halt["completed"],
                    state=drive.stop_observation()["state"], restart_allowed=drive.halt["restart_allowed"])


def run(args):
    binary = args.bridge.with_name("loop_bridge_l3")
    startup(binary)
    rows, samples = [], []

    choices = iter((patrol_actor(1), patrol_actor(2)))

    def probe(_mode):
        actor = next(choices)
        act = actor.act

        def observed(state):
            prior = decode_feedback(drive.report, drive.seq, drive.now, session=L3_SIM)
            require(np.array_equal(state["joint_pos"][actor.order], prior.q)
                    and np.array_equal(state["joint_vel"][actor.order], prior.dq),
                    "actor did not consume the preceding L3 measurement")
            samples.append(prior.q)
            return act(state)

        actor.act = observed
        return actor

    with bridge(binary, "L3_SIM", rows) as call:
        drive = PolicyDrive(args.root, args.data/SCENE, STATION, call, policy=probe)
        drive.monitor_supply()
        settle(drive)
        motion = switch(drive)
        require(len(set(samples)) > 1 and len(samples) >= 130 and drive.status()["board"] == "L3_SIM",
                "missing L3 feedback")
        proof, _, _ = evidence(drive, rows, "L3_SIM")

    # A fresh process owns the new session. Losing one IF-12 part during
    # motion must retire the grant before any new active motor frame.
    rows = []
    with bridge(binary, "L3_SIM", rows) as call:
        drive = PolicyDrive(args.root, args.data/SCENE, STATION, call)
        drive.monitor_supply()
        settle(drive)
        loss = rejection(drive, rows, "missing")
    return dict(board="L3_SIM", simulation_only=True, physical_tx_frames=0, policy_samples=len(samples),
                motion=motion, proof=proof, missing_feedback=loss, startup_motion_refused=True,
                veto={case: local_stop(binary, args, case) for case in ("target", "watchdog")})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("root", "data", "bridge", "out"):
        parser.add_argument("--" + name, type=Path, required=True)
    args = parser.parse_args()
    validate_assets(args.root, args.data)
    result = run(args)
    args.out.write_text(json.dumps(result, sort_keys=True, indent=2) + "\n")
    print(f"PASS L3 SIM live feedback, {result['policy_samples']} policy observations")
