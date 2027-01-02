#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M9 loopback HTTP acceptance with v3 terrain and a planar SIM plant."""
import argparse
import json
import math
from pathlib import Path
import time
from uuid import uuid4

import numpy as np
from scipy.ndimage import distance_transform_edt

from hn_patrol.route import BODY_RADIUS, CampusMap
from trials.sim_http_trial import Trial, stopped, summary


STALE = "NAV2_COSTMAP_STALE"


def blocked_targets(campus):
    """Pick a cell blocked by just one layer, including clearance on all other layers."""
    u, v = campus.world_to_pixel(campus.station)
    for label, layer, other in (("KEEPOUT", campus._keepout, campus._terrain),
                                ("SIM_NOGO", campus._terrain, campus._keepout)):
        clear = distance_transform_edt(np.pad((campus._grid >= 230) & ~other, 1))[1:-1, 1:-1]
        rows, cols = np.nonzero(layer & (clear > BODY_RADIUS / campus.resolution + 2))
        assert len(rows), f"no isolated {label} test cell"
        i = ((cols - u)**2 + (rows - v)**2).argmin()
        x, y = campus.pixel_to_world((int(cols[i]), int(rows[i])))
        assert not campus.free(x, y)
        yield dict(name=label, x=x, y=y)


class CampusTrial(Trial):
    def reject(self, action, **params):
        s = self.state()
        if action in ("arm", "resume"):
            params.update(run_id=s["run_id"], expected_queue_version=s["queue_version"])
        body = dict(action=action, request_id=uuid4().hex, ticket=s["session"]["ticket"], params=params)
        return self.api("command", body, expect=(400,))

    def evidence(self, run, state):
        report = self.api("report/" + run)
        assert state["runs"][0]["id"] == report["run"]["id"] == run
        assert state["runs"][0]["status"] == report["run"]["status"]
        p = report["run"]["provenance"]
        assert p["mode"] == "SIM" and p["control"] == "M9-Web-Campus-v3"
        assert p["map_version"] == self.campus.version
        assert all(p["campus"][k] == v for k, v in self.binding.items())
        events = [e for e in state["nav2"]["events"] if e["identity"][1] == run]
        assert events == [e["detail"] for e in report["events"] if e["kind"] == "NAV2"]
        assert report["segments"] == self.segments
        track = report["trajectory"]
        assert len(track) > 2 and all(self.campus.free(*p) for p in track)
        assert all(self.campus._clear(a, b) for a, b in zip(track, track[1:]))
        # Patrol stops storing normal samples on a fault. The live stop can
        # therefore fall one sample after the last recorded 10 Hz position.
        error = math.dist(track[-1], (state["robot"]["x"], state["robot"]["y"]))
        assert error < (.15 if report["run"]["status"] == "HELD" else .05)
        peak = max(row["speed"] for row in report["samples"])
        assert peak > .05 and any(any(row["command"]) for row in report["samples"])
        return report, dict(run_id=run, provenance=p, events=events, distance_m=report["distance_m"],
                            peak_mps=peak, trajectory=track, visits=report["visits"], missed=report["missed"])

    def complete(self, run):
        def finished(s):
            campus = s["nav2"]["campus"]
            assert campus["ready"] and s["queue_state"] != "HELD", (summary(s), campus)
            assert s["session"]["mine"]
            return not s["run_id"] and s["phase"] == "IDLE" and stopped(s)

        s = self.wait(finished, 100)
        report, row = self.evidence(run, s)
        assert report["run"]["status"] == "SUCCEEDED" and not row["missed"]
        assert report["events"][-1]["kind"] == "FINISHED" and report["events"][-1]["detail"]["measured_stop"]
        visits = row["visits"]
        assert [(v["name"], v["result"]) for v in visits] == [
            ("W1", "NORMAL"), ("W2", "NORMAL"), ("HOME", "ARRIVED")]
        for visit in visits[:2]:
            assert visit["evidence"] == f"sim://synthetic/{run}/{visit['goal_id']}"
        for kind in ("acquire", "FollowPath", "succeeded"):
            assert [(e["name"], e["identity"]) for e in row["events"] if e["event"] == kind] == [
                (v["name"], [v["goal_id"], run, v["attempt"]]) for v in visits]
        for point, visit in zip(self.segments, visits):
            xy = next(e["detail"]["xy"] for e in report["events"]
                      if e["kind"] == visit["result"] and e["detail"]["goal_id"] == visit["goal_id"])
            assert math.dist(xy, (point["x"], point["y"])) <= point["radius"]
        charge, = report["charges"]
        assert charge["kind"] == "PRE" and charge["initial_soc"] < charge["required_soc"] <= charge["final_soc"]
        assert charge["started_at"] <= charge["ended_at"] <= charge["separated_at"] < visits[0]["at"]
        assert not any(any(p["command"]) for p in report["samples"] if p["at"] <= charge["separated_at"])
        assert math.dist(row["trajectory"][-1], self.campus.station) <= .2
        self.result["completed"] = dict(row, charge=charge, stopped=summary(s))

    def freeze(self, run, marker):
        moving = self.wait(lambda s: s["nav2"]["phase"] == "FOLLOWING" and s["nav2"]["active"]
                           and s["robot"]["speed"] > .05, 30)
        n = moving["nav2"]
        assert moving["run_id"] == run and n["goal"] == "W1" and n["campus"]["ready"]
        self.heartbeat(moving)
        elapsed = {}
        start = time.monotonic()
        marker.touch(exist_ok=False)  # Only the test harness watches this local file.

        def held(s):
            nav = s["nav2"]
            assert s["session"]["mine"] and s["run_id"] == run and nav["connected"]
            assert nav["actions"] == n["actions"]
            for key, seen in (("stale", nav["campus"]["reason"] == STALE),
                              ("inactive", not nav["active"] and not any(s["robot"]["command"])),
                              ("canceled", nav["canceled"] > n["canceled"]), ("stopped", stopped(s))):
                if seen:
                    elapsed.setdefault(key, round((time.monotonic() - start) * 1000))
            return s["queue_state"] == s["phase"] == "HELD" and len(elapsed) == 4 and stopped(s)

        s = self.wait(held, 10)
        c = s["nav2"]["campus"]
        assert not c["ready"] and c["reason"] == s["reason"] == STALE
        assert c["age_ms"] >= 2500
        rejected = self.reject("resume")
        assert rejected == STALE
        until = time.monotonic() + .6
        while time.monotonic() < until:
            s = self.state()
            assert held(s) and s["reason"] == STALE and not s["nav2"]["campus"]["ready"]
            time.sleep(.05)
        report, row = self.evidence(run, s)
        assert report["run"]["status"] == "HELD" and report["run"]["reason"] == STALE
        assert not row["visits"] and row["missed"] == ["W1", "W2", "HOME"]
        assert [e["event"] for e in row["events"]] == ["acquire", "FollowPath", "revoke", "canceled"]
        assert all(e["identity"] == row["events"][0]["identity"] for e in row["events"])
        self.result["freeze_costmap"] = dict(row, moving=summary(moving), stopped=summary(s),
                                            campus=c, observed_ms=elapsed, resume_rejected=rejected)
        # Stop feedback is independent of navigation. A stale map must never
        # prevent closing the stopped run, or allow another one to depart.
        self.api("command", dict(action="stop", request_id=uuid4().hex))
        stopped_state = self.wait(lambda state: not state["run_id"] and stopped(state))
        closed = self.api("report/" + run)
        assert closed["run"]["status"] == "CANCELED" and closed["run"]["reason"] == "STOP"
        assert closed["events"][-1]["detail"]["measured_stop"]
        assert stopped_state["queue_state"] == "HELD" and stopped_state["nav2"]["campus"]["latched"]
        rejected = self.reject("arm")
        assert rejected == STALE, rejected
        self.result["priority_stop"] = dict(summary(stopped_state), arm_rejected=rejected)

    def run(self, directory, terrain, marker):
        m = self.campus = CampusMap.load(directory, sim_nogo_yaml=terrain)
        metadata = self.api("map")
        if metadata["mode"] != "SIM" or metadata["synthetic"] is not False or not m.sim_nogo:
            raise ValueError("v3 campus SIM only")
        assert all(metadata[k] == v for k, v in m.metadata().items())
        points = m.demo_points()[0]
        self.segments = m.route(points)
        forbidden = list(blocked_targets(m))
        assert self.api("state")["mode"] == "SIM" and not marker.exists()
        self.token = self.api("claim", {"operator": "M9 HTTP"})["token"]
        s = self.wait(lambda s: s["session"]["mine"] and s["nav2"]["ready"]
                      and s["nav2"]["campus"]["ready"] and stopped(s), 20)
        assert s["map_version"] == m.version and not s["routes"] and not s["queue"] and not s["run_id"]
        c = s["nav2"]["campus"]
        self.binding = dict(keepout_cells=int(m._keepout.sum()), sim_nogo_cells=int(m._terrain.sum()),
                            sim_nogo_road_cells=int((m._terrain & ~m._keepout & (m._grid >= 230)).sum()),
                            source_commit=(directory / "SOURCE_COMMIT").read_text().strip())
        assert all(c[k] == v for k, v in self.binding.items())
        assert 0 <= c["age_ms"] < 2500 and len(bytes.fromhex(c["costmap_sha256"])) == 32
        self.binding["costmap_sha256"] = c["costmap_sha256"]
        self.result.update(map=metadata, campus=c, rejections=[])
        for point in forbidden:
            error = self.reject("save", name=point["name"], points=[point])
            assert "destination outside safe road" in error, error
            self.result["rejections"].append(dict(point=point, error=error))
        assert not self.state()["routes"] and not self.state()["nav2"]["actions"]
        route = self.command("save", name="M9 campus", points=points)
        self.command("approve", **route)
        approved, = self.state()["routes"]
        assert approved["approved"] and approved["id"] == route["route_id"]
        assert approved["segments"] == self.segments and approved["token"] == route["token"]
        self.result["segments"] = self.segments
        self.complete(self.patrol(route["route_id"]))
        run = self.patrol(route["route_id"])
        assert run != self.result["completed"]["run_id"]
        self.freeze(run, marker)
        self.result["passed"] = True


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--url", required=True)
    for name in ("map", "terrain", "output"):
        parser.add_argument("--" + name, type=Path, required=True)
    args = parser.parse_args()
    if not __debug__:
        parser.error("enable assertions for the campus acceptance trial")
    trial = CampusTrial(args.url.rstrip("/"))
    try:
        trial.run(args.map.expanduser(), args.terrain.expanduser(), args.output.parent / "freeze_costmap")
        print("PASS campus v3 HTTP patrol, keepout, terrain, stale costmap and blocked resume")
    finally:
        args.output.write_text(json.dumps(trial.result, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
        if trial.token:
            trial.api("release", {}, expect=(200, 403))
