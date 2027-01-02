#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Drive the guarded loopback SIM through the same endpoint and frame contract as the browser."""
import argparse
from base64 import b64decode
import hashlib
import json
from pathlib import Path
import time
from uuid import uuid4

from hn_patrol.control import keyboard
from hn_patrol.route import CampusMap
from trials.mission_http_trial import Operator
from sim_scenarios.pilot_corridor import points, home
from trials.sim_http_trial import stopped, summary


class Controller(Operator):
    def state(self, renew=True):
        start = time.monotonic_ns()
        s = super().state(False)
        end = time.monotonic_ns()
        o, r = s["observation"], s["robot"]
        assert start//10**6 <= o["snapshot_ms"] <= end//10**6
        cam = s.get("camera")
        if cam:
            raw = b64decode(cam["rgb"], validate=True)
            assert len(raw) == cam["width"]*cam["height"]*3 and hashlib.sha256(raw).hexdigest() == cam["sha256"]
            assert o["snapshot_ms"] - cam["captured_ms"] == cam["age_ms"]
        self.result["polls"].append(dict(start=start, end=end, observation=o, pose=[r["x"], r["y"], r["yaw"]],
                                         step=round(s["nav2"]["clock_s"]*50), camera=cam and cam["step"],
                                         digest=cam and cam["sha256"], run=s["run_id"], phase=s["phase"],
                                         generation=s.get("teleop", {}).get("generation"), command=r["command"]))
        if renew and time.monotonic() - self.beat >= .35:
            self.heartbeat(s)
        return s

    def key(self, key, case):
        ready = self.wait(lambda s: s["nav2"]["motion_stopped"] and s["teleop"]["ready"]
                          and s["robot"]["camera_fresh"], 15)
        start = ready["nav2"]["clock_s"]
        camera = ready["camera"]["step"]
        generation = self.manual(ready, pressed=False, prepare=True, frame_step=camera)["generation"]
        self.heartbeat(self.state(False))
        s = self.wait(lambda s: s["teleop"]["fresh"], 5)
        _, (vx, vy, wz) = keyboard(key, deadman=True)
        params = dict(pressed=True, generation=generation, keys=key, vx=vx, vy=vy, wz=wz)
        # The two turns are asymmetric. Close the last turn on the M1
        # heading, leaving room for the remaining steps after key release.
        initial = ready["robot"]["yaw"]
        until = s["nav2"]["clock_s"] + (1.65 if key == "KeyZ" else 1.4)
        begin = time.monotonic()
        active = False
        while s["nav2"]["clock_s"] < until:
            assert time.monotonic() - begin < 6 and s["phase"] == s["queue_state"] == "HELD"
            assert s["run_id"] == ready["run_id"] and not s["nav2"]["goal"]
            if case == "freeze" and (not s["teleop"]["generation"] or s["camera"]["age_ms"] >= 155):
                break
            if (active and key == "KeyX" and s["robot"]["yaw"] <= min(.12, initial-.22)):
                break
            self.manual(s, **params, frame_step=s["camera"]["step"])
            if time.monotonic() - self.beat >= .35:
                self.heartbeat(s)
            time.sleep(.005)
            s = self.state(False)
            active |= s["teleop"]["active"] and any(s["robot"]["command"])
        assert active
        if case == "disconnect":
            previous = self.token
            self.wait(lambda x: not x["session"]["owner"], 6, renew=False)
            self.api("teleop", dict(params, seq=self.input_seq+1, frame_step=camera), token=previous, expect=(403,))
            self.token = self.api("claim", {"operator": "M33 reconnect"})["token"]
        elif case == "freeze":
            frozen = self.wait(lambda x: not x["robot"]["camera_fresh"] and not x["teleop"]["generation"], 5)
            assert not any(frozen["robot"]["command"]) and frozen["teleop"]["reason"] == "CAMERA_EXPIRED"
            self.result["expired_step"] = frozen["camera"]["step"]
        else:
            self.manual(s, pressed=False, generation=generation)
        s = self.wait(lambda x: x["nav2"]["motion_stopped"] and not x["teleop"]["generation"]
                      and not x["nav2"]["active"] and x["robot"]["camera_fresh"], 18)
        assert s["run_id"] == ready["run_id"] and s["phase"] == "HELD" and not any(s["robot"]["command"])
        denial = self.manual(s, expect=(400,), **params, frame_step=s["camera"]["step"])
        assert denial == "TELEOP_GENERATION"
        self.result["keys"].append(dict(key=key, generation=generation, start=start, end=s["nav2"]["clock_s"],
                                        stale=denial, pose=[s["robot"][k] for k in ("x","y","yaw")]))
        print("M33 stopped", key, generation, self.result["keys"][-1]["pose"], flush=True)
        return s

    def approve(self, kind):
        s = self.wait(lambda x: x["detour"] and stopped(x), 12)
        proposal = s["detour"]
        assert proposal["kind"] == kind and proposal["run_id"] == s["run_id"]
        assert self.denied(s) == "DETOUR_APPROVAL_REQUIRED"
        bad = dict(action="resume", request_id=uuid4().hex, ticket=s["session"]["ticket"],
                   params=dict(run_id=s["run_id"], expected_queue_version=s["queue_version"], detour_token="old"))
        assert self.api("command", bad, expect=(400,)) == "DETOUR_APPROVAL_REQUIRED"
        self.result["approved"] = proposal
        self.command("resume", detour_token=proposal["token"])
        self.wait(lambda x: x["attempt"] == 2 and x["nav2"]["active"] and x["phase"] == "NAV", 20)

    def corridor(self, campus):
        self.claim()
        route = self.command("save", name="전정대 우회", points=points(campus), home=home(campus))
        self.command("approve", **route)
        run = self.patrol(route["route_id"])
        self.wait(lambda x: x["phase"] == "WAIT_CLEAR" and x["exclusions"], 30)
        self.approve("DETOUR")
        end = self.wait(lambda x: not x["run_id"] and stopped(x) or x["phase"] == "HELD", 90)
        assert end["phase"] == "IDLE" and end["queue_state"] != "HELD", summary(end)
        return run

    def run(self, directory, case):
        campus = CampusMap.load(directory, sim_nogo_yaml=directory/"sim_nogo.yaml")
        self.result.update(case=case, polls=[], keys=[], samples=[], station=campus.station)
        if case == "corridor":
            run = self.corridor(campus)
        else:
            run = self.prepare(campus, 1)
            self.wait(lambda s: s["robot"]["x"] > campus.station[0]+.28, 12)
            self.command("pause")
            for letter in ("WSADZX" if case == "pilot" else "W"):
                s = self.key("Key"+letter, case)
            if case == "disconnect":
                assert self.denied(s) == "SIM_RESTART_REQUIRED"
                self.result["denied"] = "SIM_RESTART_REQUIRED"
            else:
                self.approve("REJOIN")
                self.finish_route(run)
        report = self.api("report/"+run)
        self.result["report"] = report
        assert report["run"]["id"] == run
        if case == "disconnect":
            assert report["run"]["status"] == "HELD" and not report["visits"]
        else:
            names = ["W1", "W2", "HOME"] if case == "corridor" else ["W1", "HOME"]
            assert report["run"]["status"] == "SUCCEEDED" and [v["name"] for v in report["visits"]] == names
            assert not report["missed"]
        self.result["passed"] = True


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--url", required=True)
    cli.add_argument("--map", type=Path, required=True)
    cli.add_argument("--case", choices=("pilot", "freeze", "disconnect", "corridor"), required=True)
    cli.add_argument("--output", type=Path, required=True)
    args = cli.parse_args()
    if not __debug__:
        cli.error("assertions required")
    op = Controller(args.url)
    try:
        op.run(args.map, args.case)
    finally:
        try:
            if op.token:
                op.api("release", {}, expect=(200,403))
        finally:
            args.output.write_text(json.dumps(op.result, ensure_ascii=False, allow_nan=False)+"\n")
