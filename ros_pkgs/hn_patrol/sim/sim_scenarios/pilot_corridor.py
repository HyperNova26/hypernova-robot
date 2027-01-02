#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M33 SIM campus route and reproducible closure / localization trials on v3."""
from pathlib import Path
import argparse
import json
import math

from hn_patrol.corridor import CorridorPatrol, clear, covered
from hn_patrol.engine import Observation
from hn_patrol.route import BODY_RADIUS


def points(campus):
    x, y = campus.station
    return [dict(name=f"W{i}", x=x+dx, y=y, required=True, inspect=True)
            for i, dx in enumerate((1., 4.), start=1)]


def home(campus):
    x, y = campus.station
    return dict(x=x, y=y, original=[[x+3.25, y-.75], [x+1.75, y-.75]])


def intrusion(campus, blocked=False):
    """A side intrusion can be skirted. A centered disk closes the entire approved width."""
    x, y = campus.station
    return [x+2.5, y if blocked else y+.52, .10]


def offline_grid(campus):
    """Admission fixture for this offline matrix, not evidence of a running Nav2 server."""
    from types import SimpleNamespace as Record
    import numpy as np
    occupied = (campus._grid < 90) | ~campus._road
    values = np.where(occupied, 100, np.where(campus._grid < 230, -1, 0)).astype(np.int8)
    origin = Record(position=Record(x=campus.origin[0], y=campus.origin[1], z=0.),
                    orientation=Record(x=0., y=0., z=0., w=1.))
    return Record(info=Record(width=campus.width, height=campus.height, resolution=campus.resolution, origin=origin),
                  header=Record(frame_id="pair360_map", stamp=Record(sec=1, nanosec=0)), data=values[::-1].ravel())


class Trial:
    """Ideal planar tracker. The live FollowPath and firmware loops have separate trials."""

    def __init__(self, campus, grid):
        self.now = 100.
        self.p = CorridorPatrol(":memory:", campus, nav2_costmap=grid, clock=lambda: self.now)
        self.p.control_version = "M33-offline-corridor"
        self.xy, self.yaw = list(campus.station), 0.
        self.rest = .5
        self.soc = .70
        self.samples = []
        self.rejected = []
        self.p.tick(Observation(*self.xy))
        self.saved = self.p.command("save", "save", name="M33", points=points(campus), home=home(campus))
        self.p.command("approve", "approve", **self.saved)
        self.p.command("enqueue", "enqueue", route_id=self.saved["route_id"])
        self.p.command("arm", "arm")
        self.tick()
        self.run = self.p.state["run_id"]
        self.waypoint()
        assert self.p.state["idx"] == 1 and self.p.state["goal"]["name"] == "W2"

    def tick(self, target=None, **fields):
        p, a = self.p, self.xy
        self.now = round(self.now+.05, 3)
        speed = 0.
        if target is not None and math.dist(a, target) > 1e-8:
            assert p.state["goal"] and p.state["phase"] == "NAV"
            delta = math.dist(a, target)
            step = min(.02, delta)
            self.xy = [x + step*(y-x)/delta for x, y in zip(a, target)]
            self.yaw = math.atan2(target[1]-a[1], target[0]-a[0])
            assert p.step_allowed(a, self.xy) and p.map._clear(a, self.xy)
            self.soc -= p.energy.cost(step)
            speed = step/.05
        self.rest = 0. if speed else self.rest+.05
        g = p.tick(Observation(*self.xy, self.yaw, speed, self.rest >= .5, self.soc, **fields))
        s = p.state
        self.samples.append([self.now, *self.xy, speed, s["phase"], s["idx"], s["reason"]])
        return g

    def waypoint(self):
        p = self.p
        g = p.state["goal"]
        for target in g["path"]:
            while math.dist(self.xy, target) > 1e-8:
                self.tick(target)
        assert p.arrive(g["id"], self.run, g["attempt"])
        while self.rest < .5:
            self.tick()
        if p.state["phase"] == "INSPECT":
            assert p.inspect("NORMAL", "sim://m33/fixture", run_id=self.run, attempt=g["attempt"],
                             goal_id=g["id"], captured_at=self.now)
            self.soc -= p.energy.per_inspection
        self.tick()

    def reject(self, expected, **args):
        try:
            self.p.command("denied"+str(len(self.rejected)), "resume", **args)
        except ValueError as exc:
            assert str(exc) == expected, (exc, expected)
            self.rejected.append(expected)
        else:
            raise AssertionError("unauthorized reactivation")
        assert self.p.state["goal"] is None

    def registration(self):
        from hn_patrol.localization import ScanLocalizer
        from sim_models.sensor_plant import SensorPlant
        plant = SensorPlant(self.p.map, "patrol", seed=33)
        plant.pose[:] = [*self.xy, self.yaw]
        local = ScanLocalizer(self.p.map, [*self.xy, self.yaw])
        local.predict(.02, [0., 0., 0.])
        local.correct(.02, [0.]*180)
        assert local.mode == "LOST"
        self.tick(nav_fault="LOCALIZATION_LOST")
        for _ in range(12):
            self.tick()
        self.reject("LOCALIZATION_LOST")
        for _ in range(2):
            # Recovered scans are independent of the invalid frame. Apply the
            # corrected estimate as an observation before requesting motion.
            fix = self.p.relocalize(self.now, plant._scan(0.).tolist())
            self.xy, self.yaw = fix[:2], fix[2]
            self.tick()
            if _ == 0:
                stale = self.p.snapshot()["detour"]["token"]
                for i in range(4):
                    self.tick()
                self.reject("LOCALIZATION_LOST", detour_token=stale)

    def execute(self, case):
        p = self.p
        target = p.state["goal"]["path"][-1]
        for _ in range(10):
            self.tick(target)
        started = self.now
        if case == "localization":
            self.registration()
        else:
            p.set_exclusions([intrusion(p.map, blocked=case == "blocked")])
            for _ in range(20):
                self.tick()
            assert p.state["phase"] == "WAIT_CLEAR"
            self.reject("WAIT_FOR_CLEARANCE")
            if case == "temporary":
                p.set_exclusions([])
            for _ in range(42):
                self.tick()
                if p.state["phase"] == "HELD":
                    break
        elapsed = self.now-started
        review = p.snapshot()["detour"]
        if case == "blocked":
            assert not review and p.state["reason"] == "INTERVENTION"
            self.reject("DETOUR_APPROVAL_REQUIRED")
        else:
            assert review["kind"] == {"temporary": "REJOIN", "persistent": "DETOUR",
                                      "localization": "RELOCALIZED"}[case]
            self.reject("DETOUR_APPROVAL_REQUIRED")
            self.reject("DETOUR_APPROVAL_REQUIRED", detour_token="not-reviewed")
            p.command("approved", "resume", run_id=self.run, detour_token=review["token"])
            self.tick()
            self.waypoint()
            self.waypoint()
        report = p.report(self.run)
        assert report["run"]["status"] == ("HELD" if case == "blocked" else "SUCCEEDED")
        assert [v["name"] for v in report["visits"]] == (["W1"] if case == "blocked" else ["W1", "W2", "HOME"])
        assert report["missed"] == (["W2", "HOME"] if case == "blocked" else [])
        assert report["segments"] == p.snapshot()["routes"][0]["segments"]
        assert all(v == 0 for t, _, _, v, phase, _, _ in self.samples if phase in ("WAIT_CLEAR", "HELD"))
        result = dict(case=case, run=self.run, status=report["run"]["status"], reason=report["run"]["reason"],
                      wait_s=round(elapsed, 3), rejected=self.rejected, review=review)
        if case == "persistent":
            disk, = review["obstacles"]
            leg = report["segments"][1]["path"]
            assert not clear(leg, [disk]) and clear(review["path"], [disk])
            trace = [[x, y] for _, x, y, _, _, i, _ in self.samples if i == 1]
            assert all(covered(a, b, leg) for a, b in zip(trace, trace[1:]))
            result.update(min_gap_m=min(math.dist(disk[:2], p) for p in trace)-BODY_RADIUS-disk[2],
                          max_deviation_m=max(abs(y-leg[0][1]) for x, y in trace))
            assert result["min_gap_m"] > 0 and 0 < result["max_deviation_m"] <= .5
        return dict(summary=result, report=report, samples=self.samples)


def run(data, output):
    from campus_runtime import CampusInputs, SOURCE
    output.mkdir(parents=True, exist_ok=True)
    inputs = CampusInputs.prepare(data/"nav2_v3", data/"pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml", output)
    grid = offline_grid(inputs.campus)
    summary = dict(simulation_only=True, hardware_approved=False, source=SOURCE, map_version=inputs.campus.version,
                   costmap="generated offline from v3 layers", tracker="ideal planar 20 Hz", cases={})
    for case in ("temporary", "persistent", "blocked", "localization"):
        trial = Trial(inputs.campus, grid)
        try:
            record = trial.execute(case)
            summary["cases"][case] = record["summary"]
            (output/f"{case}.json").write_text(json.dumps(record, ensure_ascii=False, allow_nan=False)+"\n")
            print("PASS M33 offline corridor", case, record["summary"]["status"])
        finally:
            trial.p.close()
    (output/"corridor.json").write_text(json.dumps(summary, indent=2, allow_nan=False)+"\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    if not __debug__:
        parser.error("assertions required")
    args = parser.parse_args()
    run(args.data, args.output)
