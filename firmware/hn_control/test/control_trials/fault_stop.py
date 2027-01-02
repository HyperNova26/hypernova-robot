#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Offline M37. Revoke the actual patrol proposal and score a separate free body."""
import argparse
from pathlib import Path

import mujoco
import numpy as np

from gait_assets import SCENE, validate_assets
from hn_gateway.diagnostics import FaultHistory
from hn_patrol.route import STATION
from hn_policy.session import NOMINAL
from motor_audit import metrics
from motor_loop import ALL, bridge
from control_trials.motor_trial import dump, load
from wire_audit import _if12, audit
from robot_world import PERIOD, require
from stop_scenario import Scenario, observer_input
from control_trials.stop_trial import compare_or_record
from drive_loop import BOARD, ZERO
from passive_support import Catch, audit_catch
from policy_drive import PolicyDrive
from control_trials.policy_trial import FAULTS, FORWARD, arm, settle, step
from sim_models.patrol_plant import actor

# case, final veto, owner, additional walking ticks, payload, secondary event
CASES = (
    ("brake_only", "revoked", 1, 0, 0, ""),
    ("auto", "revoked", 1, 0, 0, ""),
    ("teleop", "revoked", 2, 4, 0, ""),
    ("short", "short", 1, 8, 1, ""),
    ("expired", "expired", 1, 12, 1, ""),
    ("source", "source", 1, 4, 0, ""),
    ("bad_report", "missing", 1, 0, 0, ""),
    ("prior_interlock", "revoked", 1, 0, 0, ""),
    *((name, "revoked", 1, 0, 0, name) for name in
      ("cut", "crc", "interlock", "rail_down", "supply_lost", "late_catch", "partial_catch")),
)


def trial(args, case, refusal, mode, phase, kg, second):
    rows = []
    catch = {"late_catch": Catch(delay_us=70000), "partial_catch": Catch(axes=ALL ^ (1 << 11))}.get(second)
    legacy = case in ("brake_only", "bad_report")
    inhibited = case == "prior_interlock"
    with bridge(args.bridge, BOARD, rows) as raw:
        corrupt = False

        def call(op, us, *values):
            nonlocal corrupt
            if corrupt and op == "reply" and values[0] == 11:
                damaged = bytearray.fromhex(values[1])
                damaged[7] ^= 1
                values = (11, damaged.hex())
                corrupt = False
            return raw(op, us, *values)

        call.board = raw.board
        d = PolicyDrive(args.root, args.data/SCENE, STATION, call, policy=actor, load=kg, catch=catch)
        if case != "brake_only":
            d.monitor_supply()
        settle(d)
        arm(d, 11, mode=mode)
        for _ in range(65+phase):
            require("grant_seq" in step(d, 11, FORWARD, mode=mode), "missing approved gait")
        prefix, seq, event = len(rows), d.seq, d.now
        wire = audit([r for r in rows if r["op"] != "supply"], BOARD, "nominal")
        require(wire["completed"] == seq and wire["go_replies"] == 12*seq, "incomplete prefix")
        history = FaultHistory(case, BOARD, d.report)
        if inhibited:
            d.world.disconnect_power(event)
            require(call("interlock", event)["ok"], "prior interlock")
        veto = step(d, 11, FORWARD, mode=mode, fault=refusal)
        require(veto["refusal"] == FAULTS[refusal] and "commit_ns" not in veto and
                d.halt and d.event == event and not d.session.control.session.bound and
                d.halt["stop"] == (1 if legacy else 2 if inhibited else 14) and d.command == ZERO, "bad handover")
        if not legacy and not inhibited:
            requests = [r for r in rows[prefix:] if r["op"] == "host_stop"]
            require(len(requests) == 1 and requests[0]["ok"] and len(requests[0]["if12"]) == 1 and
                    not any(_if12(requests[0]["if12"][0], BOARD, 0x13, 0, seq)),
                    "invalid IF-12 handover")
        history.observe(case, BOARD, d.now, d.halt, d.stop_observation())
        trip = event + 30*PERIOD
        for n in range(1, 250):
            if second and n == 30:
                require(d.now == trip and d.halt["completed"] == 30, "wrong injection boundary")
                if second == "crc":
                    corrupt = True
                else:
                    op = "rail_down" if catch else second
                    if op in ("interlock", "rail_down"):
                        d.world.disconnect_power(trip)
                    result = call(op, trip)
                    require(result["ok"], f"secondary {op}")
                    if op == "rail_down":
                        request = call("evidence", trip)
                        require(request["catch_requested"] and request["requested_us"] == trip, "catch request")
                    if catch:
                        d.world.trip(trip)
            step(d, 11, mode=mode)
            if n == 30 and second == "supply_lost":
                require(call("evidence", trip+1999)["local_active"] and
                        call("evidence", trip+2000)["inhibited"], "power freshness boundary")
            require(d.command == ZERO and not d.still, "restarted")
            if n < 249:
                require(not d.final_veto_stop_confirmed(), "premature veto stop")
            if not legacy and n < 249:
                require(d.stop_observation()["state"] != "SUPPORTED", "short observation window")

        end = d.now
        require(end-event == 5000000 and not corrupt, "incomplete fault trial")
        final = call("evidence", end)
        require(not final["restart_allowed"] and not final["support_confirmed"], "false support")
        require(not any(r["op"] == "begin" or (r["op"] == "send" and r["tx"])
                        or r["accepted"] != seq or r["confirmed"] != seq or r["stop"] != d.halt["stop"]
                        for r in rows[prefix:]), "host traffic or changed first cause")
        require(all(not r["support_confirmed"] and not r["restart_allowed"]
                    for r in rows[prefix:] if r["op"] == "evidence"), "false MCU verdict")
        if second:
            cutoff = trip + {"crc": 570, "supply_lost": 2000}.get(second, 0)
            brake = second in ("crc", "cut")
            require(not final["local_active"] and final["catch_requested"] and final["requested_us"] == cutoff
                    and final["inhibited"] != brake and final["motion_state"] == 3
                    and final["fault_axes"] == (2048 if second == "crc" else 0)
                    and final["brake_answered"] == (ALL if brake else 0)
                    and all(not r.get("tx") or (r["op"] == "brake" and brake and r["us"] >= cutoff+250)
                            for r in rows[prefix:] if r["us"] >= cutoff), "secondary fault isolation")
        elif inhibited:
            require(final["inhibited"] and final["catch_requested"] and
                    not any(r.get("tx") for r in rows[prefix:]), "overrode prior interlock")
        elif legacy:
            require(final["brake_answered"] == ALL and not final["local_active"], "expected CUT")
        else:
            require(final["local_active"] and final["completed"] == 250 and not final["brake_sent"]
                    and final["fresh_axes"] == ALL and final["motion_state"] == 2, "missing local hold")
        retry = call("begin", end, seq+1, end, end+40000, *NOMINAL)
        require(not retry["ok"] and not retry["if12"] and not call("send", end)["tx"], "host restart")
        trace = d.world.trace()
        if catch:
            audit_catch(trace, trip, catch)
        stats = metrics(trace, event, d.world.targets)
        obs = call("assess", end, observer_input(trace, event, d.halt, Scenario()))
        rows.pop()
        require(obs["ok"] and (obs["state"] == "UNSAFE" or obs["samples"] == 4001) and obs["fault_latched"] and
                not any(obs[k] for k in ("early", "old", "automatic", "eligible", "repeat", "rebound"))
                and (obs["state"] == "SUPPORTED") == stats["supported_stop"]
                and obs["state"] == d.stop_observation()["state"], "independent observer mismatch")
        expected = (not legacy and not inhibited and not second) or case == "late_catch"
        require(stats["supported_stop"] == expected, "unexpected physical result")
        # The late passive catch can hold the body without live, healthy MCU control.
        require(d.final_veto_reason == (None if case == "bad_report" else FAULTS[refusal])
                and d.final_veto_stop_confirmed() == (not legacy and not inhibited and not second)
                and not d.still, "incorrect final veto termination")
        diagnosis = history.observe(case, BOARD, end, d.halt, d.stop_observation())
        require(diagnosis["hardware_support"] == "UNKNOWN" and not diagnosis["restart_allowed"],
                "unsafe diagnostics")
    return dict(case=case, refusal=veto["refusal"], mode=mode, phase_ms=phase*20, payload_kg=kg,
                final_veto_stop_confirmed=d.final_veto_stop_confirmed(), event_us=event, wire=wire,
                final=final, observer=obs, metrics=stats, diagnosis=diagnosis), rows, trace


def run(args):
    require(mujoco.__version__ == "3.12.0", "unexpected MuJoCo version")
    summary = dict(simulation_only=True, hardware_approved=False, policy_approved=False, robots=1,
                   board=BOARD, assets=validate_assets(args.root, args.data), mujoco=mujoco.__version__,
                   numpy=np.__version__, trials={})
    if not args.replay:
        args.out.mkdir()
    for params in CASES:
        case = params[0]
        meta, rows, trace = trial(args, *params)
        hashes = compare_or_record(args.out/case, meta, rows, trace, args.replay)
        if case in ("late_catch", "partial_catch"):
            require(hashes["bus.jsonl.gz"] == summary["trials"]["rail_down"]["sha256"]["bus.jsonl.gz"],
                    "passive support changed board traffic")
        summary["trials"][case] = dict(sha256=hashes, **meta)
        print(case, meta["observer"]["state"], "restart denied")
    path = args.out/"summary.json"
    if not args.replay:
        dump(path, summary)
    require(load(path) == summary, "summary mismatch")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for arg in ("root", "data", "bridge", "out"):
        cli.add_argument("--"+arg, type=Path, required=True)
    cli.add_argument("--replay", action="store_true")
    run(cli.parse_args())
