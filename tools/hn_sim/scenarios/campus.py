# SPDX-License-Identifier: Apache-2.0
"""Two-job manual charging trial on campus v3 with both exclusion layers. MOCK only."""
import argparse
from contextlib import closing
import json
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / path) for path in ("ros_pkgs/hn_patrol", "ros_pkgs/hn_gateway", "tools")]

from hn_gateway.gateway import Gateway
from hn_patrol.attended import AttendedPatrol
from hn_patrol.queue import require
from hn_patrol.route import CampusMap
from hn_patrol.sim import Simulator
from hn_sim.scenarios.charge import confirm, observe
from hn_sim.fixtures.handoff import EPOCH, OPERATOR, field_record


def advance(sim, done):
    for _ in range(8500):
        sim.step(.1)
        s = sim.patrol.state
        if done(s):
            return
        require(s["queue_state"] != "HELD", s["reason"])
    raise RuntimeError("campus patrol timed out")


def scenario(folder, mid, campus):
    path = folder / ("mid.db" if mid else "pre.db")
    with closing(AttendedPatrol(path, campus, clock=lambda: EPOCH, mcu_boot=101)) as p:
        sim = Simulator(p)
        sim.seed_demo()
        sim.soc = .90 if mid else .55
        p.command("campus", "enqueue", route_id=1)
        second = p.command("library", "enqueue", route_id=2)["item_id"]
        p.command("start", "arm")
        if mid:
            advance(sim, lambda s: s["item"] == second and s["idx"] == 1 and s["phase"] == "NAV")
            sim.soc = .16  # Enough to return with the reserve, too little to finish the route.
        advance(sim, lambda s: s["reason"] == "FIELD_HANDOFF")
        h = dict(p.state["handoff"])
        run = h["run_id"]
        charge, = p.report(run)["charges"]
        require(h["item"] == second and h["idx"] == int(mid) and not charge["started_at"]
                and charge["kind"] == ("MID" if mid else "PRE"), "CHARGE_ORDER")
        require(p.state["queue_state"] == "HELD" and not any(sim.command)
                and math.dist(h["xy"], campus.station) <= .2, "HANDOFF_MOVING")
        note = field_record(h)
    with closing(AttendedPatrol(path, campus, clock=lambda: h["at"]+650, mcu_boot=102)) as p:
        sim = Simulator(p)
        sim.soc = .8
        app = Gateway(p, sim)
        token = app.handle("claim", body={"operator": OPERATOR})["token"]
        state = app.handle("state", token)
        require(state["queue_state"] == "HELD" and state["handoff"]["stage"] == "FIELD_REQUIRED",
                "AUTO_RESUME")
        observe(sim)
        confirm(p, "record_charge", note=note)
        state = app.handle("state", token)
        try:
            app.handle("command", token, dict(action="resume", request_id="web-bypass",
                       ticket=state["session"]["ticket"], params=dict(run_id=run,
                       expected_queue_version=state["queue_version"])))
        except ValueError as exc:
            require(str(exc) == "HANDOFF_PENDING", "WRONG_REJECTION")
        else:
            raise RuntimeError("unexpected web resume")
        sim.teleop(0., 0., 0., False)
        require(not sim.teleop(.2, 0., 0., True), "TELEOP_BYPASS")
        for action in ("approve_idle", "approve_queue", "resume_attended"):
            observe(sim)
            confirm(p, action)
        goal = observe(sim)
        require(goal and goal["attempt"] == 2 and goal["name"] == ("W2" if mid else "W1"), "WRONG_GOAL")
        advance(sim, lambda s: s["item"] is None)
        report = p.report(run)
        require([r["status"] for r in p.snapshot()["runs"]] == ["SUCCEEDED", "SUCCEEDED"]
                and len(report["charges"]) == 1 and not report["missed"] and report["run"]["final_soc"] >= .1
                and math.dist(report["trajectory"][-1], campus.station) <= .2, "INCOMPLETE_PATROL")
        require(not any(note["logic_off"] <= row["at"] <= note["detached"] for row in report["samples"]),
                "SYNTHESIZED_SAMPLE")
        visits = [[r["name"], r["attempt"]] for r in report["visits"]]
        require(visits == [["W1", 1 if mid else 2], ["W2", 2], ["HOME", 2]], "VISIT_ORDER")
        return dict(kind=charge["kind"], run_id=run, required=h["required_soc"], at_station=h["soc"],
                    measured=report["charges"][0]["final_soc"], final_soc=report["run"]["final_soc"],
                    distance_m=report["distance_m"], resume=goal["name"], web_bypass=False, visits=visits)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    grid = CampusMap.load(args.data/"nav2_v3",
                          sim_nogo_yaml=args.data/"pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml")
    with TemporaryDirectory(prefix="hn-campus-handoff-") as work:
        result = dict(map_version=grid.version, station=grid.station, terrain=grid.sim_nogo,
                      simulation_only=True, hardware_approved=False, checks_passed=True,
                      cases=[scenario(Path(work), mid, grid) for mid in (False, True)])
    with args.out.open("x") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write("\n")
