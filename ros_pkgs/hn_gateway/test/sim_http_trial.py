#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Black-box M8 trial against an already running, dedicated loopback SIM gateway."""
import argparse
from http.client import HTTPConnection
import json
import math
from pathlib import Path
import time
from urllib.parse import urlsplit
from uuid import uuid4


def summary(s):
    n, r = s["nav2"], s["robot"]
    return dict(run_id=s["run_id"], queue=s["queue_state"], phase=s["phase"], reason=s["reason"],
                nav={k: n[k] for k in ("phase", "goal", "reason", "motion_reason", "active", "stopped",
                                       "generation", "actions", "canceled", "clock_s")},
                xy=[r["x"], r["y"]], speed=r["speed"], command=[r["vx"], r["vy"], r["wz"]])


def stopped(s):
    n, r = s["nav2"], s["robot"]
    return (n["phase"] == "IDLE" and not n["active"] and n["stopped"] and r["speed"] < .02
            and abs(r["angular_speed"]) < .05 and not any((r["vx"], r["vy"], r["wz"])))


class Trial:
    def __init__(self, url):
        parsed = urlsplit(url)
        if not parsed.port or url != f"http://127.0.0.1:{parsed.port}":
            raise ValueError("a dedicated http://127.0.0.1:PORT SIM server is required")
        self.url, self.port = url, parsed.port
        self.token, self.seq, self.beat = "", 0, 0.
        self.result = dict(passed=False, mode="SIM", interruptions=[])

    def api(self, path, body=None, *, token=None, expect=(200,)):
        h = {"Origin": self.url, "X-HN-Session": self.token if token is None else token,
             "Content-Type": "application/json"}
        c = HTTPConnection("127.0.0.1", self.port, timeout=5)
        try:
            c.request("GET" if body is None else "POST", "/api/" + path,
                      None if body is None else json.dumps(body, allow_nan=False), h)
            response = c.getresponse()
            data = json.loads(response.read())
            assert response.status in expect, (path, response.status, data.get("error"))
            return data if response.status == 200 else data["error"]
        finally:
            c.close()

    def state(self, renew=True):
        s = self.api("state")
        assert s["mode"] == "SIM"
        self.result["last"] = summary(s)
        if renew and time.monotonic() - self.beat >= .35:
            self.heartbeat(s)
        return s

    def heartbeat(self, s):
        self.seq += 1
        self.beat = time.monotonic()
        self.api("heartbeat", dict(seq=self.seq, ticket=s["session"]["ticket"]))

    def wait(self, condition, timeout=6, renew=True):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            s = self.state(renew)
            if condition(s):
                return s
            time.sleep(.05)
        raise AssertionError(("SIM timeout", self.result["last"]))

    def claim(self):
        self.token = self.api("claim", {"operator": "M8 HTTP"})["token"]
        self.beat = 0.
        return self.wait(lambda s: s["session"]["mine"] and s["nav2"]["ready"] and stopped(s), 15)

    def command(self, action, **params):
        s = self.state()
        if action in ("arm", "pause", "resume", "enqueue"):
            params["expected_queue_version"] = s["queue_version"]
            if action != "enqueue":
                params["run_id"] = s["run_id"]
        self.last_request = dict(action=action, request_id=uuid4().hex, params=params,
                                 ticket=s["session"]["ticket"])
        return self.api("command", self.last_request)

    def patrol(self, route_id):
        self.command("enqueue", route_id=route_id)
        if self.state()["queue_state"] != "ARMED":
            self.command("arm")
        return self.wait(lambda s: s["run_id"] is not None)["run_id"]

    def complete(self, run):
        s = self.wait(lambda s: not s["run_id"] and s["phase"] == "IDLE" and stopped(s), 36)
        report = self.api("report/" + run)
        assert s["runs"][0]["id"] == report["run"]["id"] == run
        assert s["runs"][0]["status"] == report["run"]["status"] == "SUCCEEDED"
        visits, track = report["visits"], report["trajectory"]
        assert [(v["name"], v["result"]) for v in visits] == [
            ("W1", "NORMAL"), ("W2", "NORMAL"), ("HOME", "ARRIVED")]
        assert not report["missed"] and all(v["evidence"] for v in visits[:2])
        charge, = report["charges"]
        assert charge["kind"] == "PRE" and charge["initial_soc"] < charge["final_soc"]
        assert charge["started_at"] <= charge["ended_at"] <= charge["separated_at"] < visits[0]["at"]
        events = [e for e in s["nav2"]["events"] if e["identity"][1] == run]
        assert report["run"]["provenance"]["control"] == "M8-Web-Nav2"
        assert [e["detail"] for e in report["events"] if e["kind"] == "NAV2"] == events
        assert report["events"][-1]["kind"] == "FINISHED" and report["events"][-1]["detail"]["measured_stop"]
        for visit in visits[:2]:
            assert visit["evidence"] == f"sim://synthetic/{run}/{visit['goal_id']}"
        for event in ("FollowPath", "succeeded"):
            assert [(e["name"], e["identity"]) for e in events if e["event"] == event] == [
                (v["name"], [v["goal_id"], run, v["attempt"]]) for v in visits]
        assert len(track) > 10 and math.dist(track[-1], (0., 0.)) < .2
        assert math.dist(track[-1], (s["robot"]["x"], s["robot"]["y"])) < .05
        peak = max(p["speed"] for p in report["samples"])
        assert peak > .05 and max(p[0] for p in track) > 1.3 and report["distance_m"] > 2.5
        self.result["completed"] = dict(run_id=run, visits=visits, charge=charge, events=events,
                                        distance_m=report["distance_m"], peak_mps=peak, trajectory=track)

    def interrupt(self, run, action):
        s = self.wait(lambda s: s["nav2"]["phase"] == "FOLLOWING" and s["nav2"]["active"]
                      and s["robot"]["speed"] > .05, 15)
        n = s["nav2"]
        assert s["run_id"] == run
        prior = self.result["interruptions"]
        if prior:
            assert n["generation"] > prior[-1]["moving"]["nav"]["generation"]
        goal = next(e for e in reversed(n["events"]) if e["event"] == "FollowPath")
        assert goal["identity"][1] == run and goal["generation"] == n["generation"]
        row = dict(action=action, moving=summary(s), observed_ms={})
        self.result["interruptions"].append(row)
        disconnected = action == "disconnect"
        start = time.monotonic()
        if disconnected:
            self.heartbeat(s)  # Final renewal. Read-only polling must not renew the session.
        elif action == "stop":
            self.api("command", dict(action="stop", request_id=uuid4().hex))  # No screen ticket.
        else:
            self.command("pause")

        def closed(state):
            nav, r = state["nav2"], state["robot"]
            elapsed = round((time.monotonic() - start) * 1000)
            if disconnected and not state["session"]["owner"]:
                row["observed_ms"].setdefault("lease_lost", elapsed)
            for key, seen in (("inactive", not nav["active"] and not any((r["vx"], r["vy"], r["wz"]))),
                              ("canceled", nav["canceled"] > n["canceled"]), ("stopped", stopped(state))):
                if seen:
                    row["observed_ms"].setdefault(key, elapsed)
            return (state["queue_state"] == state["phase"] == "HELD" and stopped(state)
                    and nav["canceled"] > n["canceled"] and (not disconnected or not state["session"]["owner"]))

        after = self.wait(closed, renew=not disconnected)
        assert after["reason"] == {"pause": "PAUSED", "disconnect": "DISCONNECTED", "stop": "STOP"}[action]
        assert after["run_id"] == (None if action == "stop" else run)
        row["stopped"] = summary(after)
        row["events"] = [e for e in after["nav2"]["events"] if e["identity"] == goal["identity"]]
        assert [e["event"] for e in row["events"]][-2:] == ["revoke", "canceled"]
        if disconnected:
            assert 1400 <= row["observed_ms"]["lease_lost"] <= 2000
            assert row["observed_ms"]["inactive"] >= 1400
            old = self.token
            self.api("command", self.last_request, token=old, expect=(403,))
            self.claim()
            assert self.token != old
            self.api("command", self.last_request, token=old, expect=(403,))
            until = time.monotonic() + .55
            while time.monotonic() < until:
                state = self.state()
                assert state["run_id"] == run and state["queue_state"] == "HELD" and stopped(state)
                assert state["nav2"]["actions"] == after["nav2"]["actions"]
                time.sleep(.05)
        if action != "stop":
            self.command("resume")

    def run(self):
        if self.api("map")["mode"] != "SIM" or self.api("state")["mode"] != "SIM":
            raise ValueError("SIM only")
        s = self.claim()
        assert not s["run_id"] and not s["queue"] and not s["nav2"]["active"]
        ticket = s["session"]["ticket"]
        self.result["rejections"] = dict(
            duplicate=self.api("claim", {"operator": "other"}, token="", expect=(400, 403)),
            inject=self.api("inject", dict(action="obstacle", request_id=uuid4().hex, ticket=ticket),
                            expect=(400, 403)),
            teleop=self.api("teleop", dict(seq=1, pressed=False, vx=0., vy=0., wz=0., ticket=ticket),
                            expect=(400, 403)))
        for key in ("inject", "teleop"):
            assert self.result["rejections"][key] == "SIM_CONTROL_UNAVAILABLE"
        route = self.command("save", name="M8 HTTP", points=[
            dict(name=f"W{i}", x=.75*i, y=0., inspect=True) for i in (1, 2)])
        self.command("approve", **route)
        self.complete(self.patrol(route["route_id"]))
        run = self.patrol(route["route_id"])
        assert run != self.result["completed"]["run_id"]
        for action in ("pause", "disconnect", "stop"):
            self.interrupt(run, action)
        report = self.api("report/" + run)
        assert report["run"]["status"] == "CANCELED" and report["run"]["reason"] == "STOP"
        assert report["run"]["attempt"] == 3
        assert [e["detail"] for e in report["events"] if e["kind"] == "NAV2"] == [
            e for row in self.result["interruptions"] for e in row["events"]]
        assert report["events"][-1]["kind"] == "FINISHED" and report["events"][-1]["detail"]["measured_stop"]
        self.result.update(passed=True, interrupted_run=run)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--url", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if not __debug__:
        parser.error("enable assertions for the HTTP acceptance trial")
    trial = Trial(args.url.rstrip("/"))
    try:
        trial.run()
        print("PASS SIM HTTP patrol, pause, session loss, explicit resumes and priority stop")
    finally:
        args.output.write_text(json.dumps(trial.result, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
        if trial.token:
            trial.api("release", {}, expect=(200, 403))
