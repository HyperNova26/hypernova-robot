#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M40 offline R7 trial. Reject both reversal signs, observe the hold and deny restart."""
import argparse
import hashlib
import json
from pathlib import Path

from gait_assets import SCENE
from hn_patrol.route import STATION
from motor_loop import bridge
from robot_world import require
from drive_loop import BOARD, ZERO
from policy_drive import PolicyDrive
from control_trials.policy_trial import arm, settle, step
from sim_models.patrol_plant import actor


def trial(args, generation, sign):
    rows = []
    with bridge(args.bridge, BOARD, rows) as call:
        d = PolicyDrive(args.root, args.data / SCENE, STATION, call, policy=actor, record=False)
        d.monitor_supply()
        settle(d)
        arm(d, generation)
        for _ in range(65):
            require("grant_seq" in step(d, generation, (sign*.45, 0., 0.)), "missing gait")
        # Inject the final correction downstream of navigation. The owner must
        # still reject the reversal even if a future path follower emits one.
        require("grant_seq" in step(d, generation, (sign*.04, 0., sign*.779)), "approach refused")
        before = d.now
        reverse = (-sign*.04, 0., -sign*.784)
        for tick in range(250):
            require(not d.fault_hold_settled(), "premature shutdown observation")
            evidence = step(d, generation, reverse if tick == 0 else ZERO)
            require("grant_seq" not in evidence and d.command == ZERO and d.event == before
                    and d.fault == "UNSUPPORTED_MOTION" and not d.halt and not d.still
                    and not d.session.control.session.bound, "lost terminal hold or walking resumed")
        require(d.now-before == 5_000_000 and d.fault_hold_settled(), "unconfirmed fault hold")
        prefix = len(rows)
        try:
            step(d, generation+1, reverse)
        except ValueError as exc:
            require(str(exc) == "motion after terminal hold", "wrong restart rejection")
        else:
            raise ValueError("restart authorized after fault")
        require(len(rows) == prefix, "restart reached the MCU")
    return dict(generation=generation, fault=d.fault, observed_us=d.now-before, quiet_samples=d.quiet,
                max_joint_rate_rad_s=max(map(abs, d.report["dq"])), shutdown_settled=True,
                healthy_stop=d.still, restart_allowed=False,
                traffic_sha256=hashlib.sha256(json.dumps(rows, sort_keys=True, allow_nan=False).encode()).hexdigest())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("root", "data", "bridge", "out"):
        parser.add_argument("--" + name, type=Path, required=True)
    args = parser.parse_args()
    results = {"forward_reverse": trial(args, 6, 1), "reverse_forward": trial(args, 7, -1)}
    args.out.write_text(json.dumps(dict(simulation_only=True, hardware_approved=False, trials=results),
                                   allow_nan=False, sort_keys=True, indent=2) + "\n")
    print("PASS M40 both directions rejected, settled hold after 5 s, restart denied")
