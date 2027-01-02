#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Two independent operator decisions after a simulated loss on the first patrol leg."""
import argparse
import json
from pathlib import Path
import time
from uuid import uuid4

from hn_patrol.route import CampusMap
from trials.patrol_http_trial import PatrolOperator
from sim_scenarios.patrol_routes import first
from trials.sim_http_trial import stopped, summary


class RecoveryOperator(PatrolOperator):
    def sample(self, name, state):
        row = super().sample(name, state)
        row.update(recovery=state.get("recovery"), ready=state["nav2"]["ready"])
        return row

    def start(self, campus):
        self.token = self.api("claim", {"operator": "M42 SIM"})["token"]
        s = self.wait(lambda x: x["nav2"]["ready"] and x["nav2"]["motion_stopped"]
                      and x["robot"]["camera_fresh"] and stopped(x), 20)
        assert s["map_version"] == campus.version and not s["routes"] and not s["queue"] and not s["runs"]
        assert not s["run_id"] and s["teleop"]["enabled"] and not s.get("recovery")
        self.sample("ready", s)
        spec = first(campus)
        x, y = campus.station
        spec.update(name="전정대 위치 복구", points=spec["points"][:1])
        spec["home"]["original"] = [[x+.54, y-.035]]
        saved = self.command("save", **spec)
        self.result.update(routes=[spec], saved=[saved])
        self.command("approve", **saved)
        queued = self.command("enqueue", route_id=saved["route_id"], scheduled_at=self.state()["now"])
        queue = self.result["queue"] = self.state()["queue"]
        assert len(queue) == 1 and queue[0]["id"] == queued["item_id"] and queue[0]["status"] == "PENDING"
        self.command("arm")
        s = self.wait(lambda x: x["nav2"]["physics"]["state"] == "WALKING" or x["phase"] == "HELD", 25)
        self.sample("moving", s)
        assert s["run_id"] and s["phase"] == "NAV" and s["nav2"]["physics"]["feedback_axes"] == 12
        assert s["item"] == queue[0]["id"] and s["nav2"]["goal"] == "W1" and s["attempt"] == 1
        return s["run_id"]

    def held_at(self, s, stage):
        rec = s["recovery"]
        assert rec["stage"] == stage and rec["run_id"] == s["run_id"] == self.result["run_id"]
        assert s["phase"] == s["queue_state"] == "HELD" and s["idx"] == 0 and s["attempt"] == 1
        assert s["nav2"]["motion_stopped"] and not s["nav2"]["active"] and not s["nav2"]["goal"]
        assert not s["goal"] and not any(summary(s)["command"]) and not s["teleop"]["generation"]
        if stage != "REVIEW":
            assert not s["detour"] and s["reason"] == "LOCALIZATION_LOST"
        return rec

    def reject(self, action, **params):
        s = self.state()
        assert s["run_id"] == self.result["run_id"]
        params.update(run_id=s["run_id"], expected_queue_version=s["queue_version"])
        request = dict(action=action, params=params, request_id=uuid4().hex, ticket=s["session"]["ticket"])
        return self.api("command", request, expect=(400,))

    def check_denials(self):
        denied = self.result["denied"] = {}
        denied["confirm_position"] = self.reject("confirm_position", token="obsolete")
        assert denied["confirm_position"] == "POSITION_CHANGED", denied
        s = self.state()
        assert s["robot"]["camera_fresh"]
        denied["manual"] = self.manual(s, expect=(400,), pressed=False, prepare=True, frame_step=s["camera"]["step"])
        assert denied["manual"] in ("LOCALIZATION_LOST", "WAIT_FOR_SAFE_STOP"), denied
        for action in ("return", "resume"):
            denied[action] = self.reject(action)
            assert denied[action] == "LOCALIZATION_LOST", denied

    def mismatch(self):
        start = time.monotonic()
        while True:
            s = self.state()
            rec = self.held_at(s, "SEARCHING")
            assert rec["reason"] in ("POSITION_DISAGREEMENT", "SCAN_MAP_CONFLICT") and not rec["token"] and not rec["pose"]
            elapsed = time.monotonic() - start
            if elapsed >= 1.1:
                self.result["held_s"] = elapsed
                return s
            time.sleep(.05)

    def recover(self, run, candidate):
        s = self.state()
        rec = self.held_at(s, "CONFIRM")
        assert rec["token"] and rec["token"] == candidate["token"] and len(rec["pose"]) == 3
        assert rec["matches"] >= 8 and rec["samples"] >= 5
        params = dict(run_id=run, expected_queue_version=s["queue_version"], token=rec["token"])
        request = dict(action="confirm_position", request_id=uuid4().hex, ticket=s["session"]["ticket"],
                       params=dict(params, expected_queue_version=s["queue_version"]-1))
        denied = self.result["denied"]
        denied["old_version"] = self.api("command", request, expect=(400,))
        assert denied["old_version"] == "QUEUE_VERSION"
        assert self.api("command", request, token="unowned", expect=(403,))
        receipt = self.command("confirm_position", **params)
        assert self.api("command", self.last_request) == receipt == {"ok": True}
        s = self.wait(lambda x: (x.get("recovery") or {}).get("stage") == "REVIEW" and x["detour"]
                      and x["nav2"]["ready"] and stopped(x), 20)
        self.held_at(s, "REVIEW")
        self.sample("review", s)
        proposal = self.result["approved"] = s["detour"]
        assert proposal["run_id"] == run and proposal["name"] == "W1" and proposal["attempt"] == 1
        assert proposal["kind"] == "RELOCALIZED" and not s.get("alignment_required")
        # A valid position approval must not double as approval of the new path.
        denied["detour"] = self.reject("resume", detour_token=rec["token"])
        assert denied["detour"] == "DETOUR_APPROVAL_REQUIRED", denied
        s = self.state()
        self.held_at(s, "REVIEW")
        assert s["detour"] == proposal
        self.command("resume", detour_token=proposal["token"])
        s = self.wait(lambda x: x["nav2"]["physics"]["state"] == "WALKING" or x["phase"] == "HELD", 25)
        self.sample("resumed", s)
        assert s["run_id"] == run and s["phase"] == "NAV" and s["attempt"] == 2
        assert s["nav2"]["goal"] == "W1" and not s["detour"] and not s.get("recovery")
        self.inspect_point(run, 1)
        s = self.return_home(run)
        assert not s["queue"] and s["phase"] == "IDLE" and s["nav2"]["motion_stopped"]
        return s

    def run(self, directory, case):
        campus = CampusMap.load(directory, sim_nogo_yaml=directory/"sim_nogo.yaml")
        self.result.update(case=case, station=campus.station, polls=[], samples=[], requests=[])
        run = self.result["run_id"] = self.start(campus)
        stage = "SEARCHING" if case == "mismatch" else "CONFIRM"
        s = self.wait(lambda x: (x.get("recovery") or {}).get("stage") == stage
                      and (stage == "CONFIRM" or x["recovery"]["reason"] == "POSITION_DISAGREEMENT")
                      and x["nav2"]["motion_stopped"] and x["robot"]["camera_fresh"], 35)
        self.sample("candidate", s)
        candidate = self.result["candidate"] = self.held_at(s, stage)
        self.check_denials()
        s = self.mismatch() if case == "mismatch" else self.recover(run, candidate)
        self.result["final"] = self.sample("held" if case == "mismatch" else "end", s)
        report = self.result["report"] = self.report(run)
        self.result.update(reports=[report], pending=s["queue"])
        assert report["run"]["id"] == run and report["run"]["item_id"] == self.result["queue"][0]["id"]
        if case == "mismatch":
            assert report["run"]["status"] == "HELD" and not report["visits"]
            assert not any(e["kind"] in ("POSITION_CONFIRMED", "PATH_PROPOSED", "PATH_APPROVED")
                           for e in report["events"])
        else:
            assert report["run"]["status"] == "SUCCEEDED" and not report["missed"]
            assert [v["name"] for v in report["visits"]] == ["W1", "HOME"]
            assert report["visits"][0]["attempt"] == 2 and report["visits"][1]["result"] == "ARRIVED"
        self.result["passed"] = True


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--url", required=True)
    cli.add_argument("--map", type=Path, required=True)
    cli.add_argument("--case", choices=("recover", "mismatch"), required=True)
    cli.add_argument("--output", type=Path, required=True)
    args = cli.parse_args()
    if not __debug__:
        cli.error("enable assertions")
    op = RecoveryOperator(args.url)
    try:
        op.run(args.map, args.case)
    finally:
        try:
            if op.token:
                op.api("release", {}, expect=(200, 403))
        finally:
            args.output.write_text(json.dumps(op.result, ensure_ascii=False, allow_nan=False) + "\n")
