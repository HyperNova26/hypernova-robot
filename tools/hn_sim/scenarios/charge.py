# SPDX-License-Identifier: Apache-2.0
"""Rehearse PRE and MID power loss through public patrol commands on a synthetic campus."""
import argparse
from contextlib import closing
from dataclasses import replace
import json
from pathlib import Path
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / path) for path in ("ros_pkgs/hn_patrol", "tools")]

from hn_patrol.attended import AttendedPatrol, BootObservation
from hn_patrol.queue import require
from hn_patrol.route import CampusMap
from hn_patrol.sim import Simulator
from hn_sim.fixtures.handoff import EPOCH, OPERATOR, field_record, until


def park(path, mid):
    with closing(AttendedPatrol(path, CampusMap.synthetic(), clock=lambda: EPOCH, mcu_boot=1)) as p:
        sim = Simulator(p)
        sim.seed_demo()
        p.command("first", "enqueue", route_id=1)
        later = p.command("later", "enqueue", route_id=2, scheduled_at=sim.now+120)["item_id"]
        p.command("daily", "schedule", route_id=2, scheduled_at=sim.now+60, weekdays=list(range(7)))
        if not mid:
            sim.inject("low_battery")
        p.command("arm", "arm")
        if mid:
            until(sim, lambda s: s["idx"] == 1 and s["phase"] == "NAV")
            sim.inject("low_battery")
        until(sim, lambda s: s["reason"] == "FIELD_HANDOFF")
        h = dict(p.state["handoff"])
        require(p.state["phase"] == p.state["queue_state"] == "HELD" and p.obs.still
                and not any(sim.command) and not sim.docked and not sim.charging, "HANDOFF_MOVING")
        charge, = p.report(h["run_id"])["charges"]
        require(charge["kind"] == ("MID" if mid else "PRE") and h["idx"] == int(mid)
                and charge["docked_at"] is None and charge["started_at"] is None, "AUTO_CHARGE")
        return h, later


def reopen(path, h, boot=2, **kwargs):
    return AttendedPatrol(path, CampusMap.synthetic(), clock=lambda: h["at"] + 650 + boot, mcu_boot=boot, **kwargs)


def observe(sim, dt=.05, **changes):
    sim.now += dt
    p = sim.patrol
    obs = BootObservation(*p.map.station, captured_at=sim.now, robot="HYPER-v1", board="L3-SIM",
                          pack="sim-6s", mcu_boot=p.mcu_boot, power_checked=True, guard_idle=True,
                          location_valid=True, estop=False, stopped=True, control="IDLE",
                          docked=False, charging=False, soc=.8)
    return p.tick(replace(obs, **changes))


def confirm(p, action, request=None, **args):
    if action != "record_charge":
        args.setdefault("operator", OPERATOR)
    return p.command(request or action, action, ticket=p.ticket(), **args)


def scenario(path, mid):
    h, later = park(path, mid)
    note = field_record(h)
    with closing(reopen(path, h)) as p:
        sim = Simulator(p)
        sim.soc = .8
        sim.step(.5)
        cid, run = h["charge_id"], h["run_id"]
        require(p.state["charge_id"] == cid and not any(sim.command) and not p.state["goal"]
                and p.report(run)["charges"][0]["ended_at"] is None, "POWER_LOSS_INFERRED")
        require(p.pending(sim.now)[0]["id"] == later, "LOST_QUEUE")
        missed = sum(e["kind"] == "MISSED" for e in p.events())
        require(missed == 1, "MISSED_SCHEDULE")
        observe(sim)
        stages = []
        for step in ("record_charge", "approve_idle", "approve_queue", "resume_attended"):
            confirm(p, step, **({"note": note} if step == "record_charge" else {}))
            stages.append(p.state["handoff"]["stage"])
            require(p.state["queue_state"] == "HELD" and not p.state["goal"], "PREMATURE_DRIVE")
            require(bool(observe(sim)) == (step == "resume_attended"), "GOAL_ORDER")
        require(p.state["phase"] == "NAV" and p.state["attempt"] == 2
                and p.state["idx"] == h["idx"] and p.state["run_id"] == run, "WRONG_RESUME")
        require(p.state["goal"]["name"] == p.report(run)["segments"][h["idx"]]["name"], "VISIT_CHANGED")
        until(sim, lambda s: s["item"] == later)
        second = p.state["run_id"]
        until(sim, lambda s: s["idx"] == 2)
        until(sim, lambda s: s["item"] is None)
        report = p.report(run)
        require(run != second and p.report(second)["run"]["status"] == report["run"]["status"] == "SUCCEEDED"
                and not p.pending(sim.now), "QUEUE_ORDER")
        visits = [v["idx"] for v in report["visits"]]
        require(visits == list(range(len(report["segments"]))) and not report["missed"], "VISITS")
        charge, = report["charges"]
        require(charge["final_soc"] == .8 and charge["separated_at"] == note["detached"]
                and charge["started_at"] == note["started"] and charge["ended_at"] == note["ended"],
                "CHARGE_RECORD")
        outage_samples = sum(note["logic_off"] <= s["at"] <= note["detached"] for s in report["samples"])
        require(not outage_samples, "SYNTHESIZED_SAMPLE")
        return dict(kind=charge["kind"], run_ids=[run, second], charge_id=cid, before=h["soc"],
                    measured=charge["final_soc"], required=h["required_soc"], next_index=h["idx"],
                    missed_schedules=missed, stages=stages, visits=visits, outage_samples=outage_samples,
                    approval_attempt=report["run"]["attempt"], completed=2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="hn-handoff-") as td:
        cases = [scenario(Path(td)/name, mid) for mid, name in enumerate(("pre.db", "mid.db"))]
    result = dict(simulation_only=True, hardware_approved=False, checks_passed=True,
                  automatic_resume=False, cases=cases)
    with args.out.open("x") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write("\n")


if __name__ == "__main__":
    main()
