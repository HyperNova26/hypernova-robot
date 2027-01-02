#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""HYPER v1 SIM. Inject faults during actual gait and through local braking."""
import argparse
import hashlib
import json
from pathlib import Path

from gait_assets import SCENE
from hn_gateway.diagnostics import FaultHistory
from hn_patrol.route import STATION
from motor_loop import ALL, bridge
from robot_world import require
from drive_loop import BOARD, ZERO
from policy_drive import PolicyDrive
from control_trials.policy_trial import FORWARD, arm, settle, step
from sim_models.patrol_plant import actor


def trial(args, case):
    rows = []
    corrupt = False
    with bridge(args.bridge, BOARD, rows) as raw:
        def call(op, us, *values):
            if corrupt and op == "reply" and values[0] == 11:
                damaged = bytearray.fromhex(values[1])
                damaged[7] ^= 1
                values = (11, damaged.hex())
            return raw(op, us, *values)

        call.board = raw.board
        d = PolicyDrive(args.root, args.data/SCENE, STATION, call, policy=actor)
        d.monitor_supply()
        settle(d)
        arm(d, 11)
        for _ in range(65):
            require("grant_seq" in step(d, 11, FORWARD), "missing approved gait")
        history = FaultHistory(case, BOARD, d.report)
        event, seq, prefix = d.now, d.seq, len(rows)
        crc = case == "persistent_crc"
        if crc:
            step(d, 11, FORWARD, fault="revoked")
            for _ in range(29):
                step(d, 11)
            require(d.halt["completed"] == 30 and d.halt["local_active"], "local support missing")
            corrupt = True
            step(d, 11)
        else:
            if case == "supply_lost":
                # Last foreground sample falls 3 ms before the next normal host tick.
                last = event - 3000
                require(call(case, last)["ok"] and not call("evidence", last+1999)["inhibited"]
                        and call("evidence", last+2000)["inhibited"], "wrong rail deadline")
            else:
                d.world.disconnect_power(event)
                require(call(case, event)["ok"], "missing interlock")
            step(d, 11, FORWARD)
        require(d.event == event and d.command == ZERO and not d.session.control.session.bound,
                "policy retained authority")
        while d.now < event + 5_000_000:
            step(d, 11)
        halt = d.halt
        diag = history.observe(case, BOARD, d.now, halt, d.stop_observation())
        require(not diag["restart_allowed"] and diag["hardware_support"] == "UNKNOWN"
                and not halt["local_active"] and not halt["support_confirmed"] and not halt["restart_allowed"]
                and all(r["accepted"] == seq and r["confirmed"] == seq for r in rows[prefix:]),
                "restart or new command after fault")
        if crc:
            require(halt["stop"] == 14 and halt["fault_axes"] == halt["brake_failed"] == 0x800
                    and halt["brake_sent"] == ALL and halt["brake_answered"] == 0x7ff
                    and diag["brake_failed_axes"] == ["RR_calf"] and diag["brake_axes"] == 11
                    and halt["catch_requested"], "lost partial brake evidence")
        else:
            require(halt["stop"] == 2 and diag["fault"] == "INTERLOCK" and halt["inhibited"]
                    and not halt["brake_sent"] and not diag["axes"]
                    and all(not r.get("tx") and r["op"] not in ("host_stop", "cut", "brake")
                            for r in rows[prefix:]), "interlock overridden or falsely attributed")
    digest = hashlib.sha256(json.dumps(rows, sort_keys=True, allow_nan=False).encode()).hexdigest()
    return dict(event_us=event, traffic_sha256=digest, diagnosis=diag,
                motion=d.stop_observation()["state"], stop=halt["stop"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("root", "data", "bridge", "out"):
        parser.add_argument("--" + name, type=Path, required=True)
    args = parser.parse_args()
    results = {}
    for case in ("interlock", "rail_down", "supply_lost", "persistent_crc"):
        results[case] = trial(args, case)
        print("PASS", case, results[case]["motion"], "restart denied")
    args.out.write_text(json.dumps(dict(simulation_only=True, hardware_approved=False, trials=results),
                                   allow_nan=False, sort_keys=True, indent=2) + "\n")
