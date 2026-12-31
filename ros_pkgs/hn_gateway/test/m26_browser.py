#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Verify one M26 inspection, physical stop and owner release in local Firefox."""
import argparse
import json
import math
from pathlib import Path

from m24_browser import Browser, local, wait_for


def physics(state):
    nav = state["nav2"]
    p = nav["physics"]
    assert state["mode"] == "SIM" and p["simulation_only"] is True and not state.get("teleop")
    assert p["board"] and type(p["seq"]) is int and p["seq"] > 0 and p["feedback_axes"] == 12
    assert not p["fault"] and p["state"] in ("STANDING", "WALKING", "SETTLING", "SUPPORTED"), p
    assert all(math.isfinite(p[k]) and p[k] >= 0 for k in ("height_m", "speed_mps", "max_joint_speed"))
    assert p["height_m"] > 0 and type(p["stopped"]) is bool
    if p["stopped"]:
        assert p["state"] in ("STANDING", "SUPPORTED") and p["speed_mps"] < .02 and p["max_joint_speed"] <= .02
    assert not nav["motion_stopped"] or p["stopped"]
    return p


class PhysicsBrowser(Browser):
    def __init__(self, args):
        self.port, self.driver, self.output = args.port, args.driver, args.output
        self.output.mkdir(parents=True, exist_ok=True)
        self.observations, self.run_id = [], None
        s = self.state()
        if (s["mode"] != "SIM" or s.get("teleop") or not s["nav2"].get("physics", {}).get("simulation_only")
                or not s["nav2"].get("sensors") or s["queue"] or s["runs"] or s["run_id"]
                or s["phase"] != "IDLE" or s["queue_state"] != "DISARMED" or s["session"]["owner"]
                or len(s["routes"]) != 1 or not s["routes"][0]["approved"]):
            raise ValueError("Expected fresh M26 --serve SIM with one approved route and no owner")
        self.board = physics(s)["board"]
        self.route = s["routes"][0]["id"]
        options = {"args": ["-headless"], "prefs": {
            "network.captive-portal-service.enabled": False, "network.connectivity-service.enabled": False,
            "datareporting.healthreport.uploadEnabled": False, "app.update.auto": False}}
        caps = {"browserName": "firefox", "moz:firefoxOptions": options}
        session = local(self.driver, "/session", {"capabilities": {"alwaysMatch": caps}})
        self.session = "/session/" + session["value"]["sessionId"]

    def observe(self, name, predicate, timeout=12):
        def check():
            s = self.state()  # Read-only observer. Only Firefox can renew the owner lease.
            p = physics(s)
            assert p["board"] == self.board
            if self.run_id:
                assert s["run_id"] in (None, self.run_id)
            return s if predicate(s, p) else None
        s = wait_for(check, timeout)
        self.observations.append(dict(name=name, run=s["run_id"], phase=s["phase"], reason=s["reason"],
                                      physics=s["nav2"]["physics"], command=s["robot"]["command"],
                                      stopped=s["nav2"]["motion_stopped"], sensors=s["nav2"]["sensors"]))
        print("PASS", name, flush=True)
        return s

    def displayed(self, moving):
        wait_for(lambda: self.js("""
            const byId = id => document.getElementById(id);
            const strip = byId('physics'), speed = byId('physics-speed').textContent;
            return strip.offsetWidth > 0 && strip.textContent.includes('MuJoCo · SIM') &&
              byId('manual-tools').hidden && !byId('sensor-summary').hidden &&
              byId('physics-axes').textContent === arguments[0] + ' · 12/12축' &&
              byId('physics-joint').textContent.includes('rad/s') &&
              byId('physics-height').textContent.includes(' m') && speed.includes('m/s') &&
              (arguments[1] ? byId('physics-state').textContent === '보행 중' && parseFloat(speed) > 0 :
                byId('physics-state').textContent === '정지 · 지지 확인' && parseFloat(speed) <= .02);
        """, self.board, moving))

    def session_dialog(self):
        self.click("#session")
        self.click('#modal-actions button[value="ok"]')

    def run(self):
        self.call("/window/rect", {"width": 1480, "height": 1110})
        self.call("/url", {"url": f"http://127.0.0.1:{self.port}/"})
        initial = self.observe("SIM physical support", lambda s, p: s["nav2"]["ready"]
                               and s["nav2"]["motion_stopped"] and s["nav2"]["sensors"]["ready"])
        self.displayed(False)
        self.session_dialog()
        self.observe("browser owner", lambda s, p: s["session"]["owner"])
        wait_for(lambda: self.js("return document.querySelector('#route').value === String(arguments[0])", self.route))
        self.click("#add-job")
        wait_for(lambda: self.js("return document.querySelector('#count').textContent === '1' && "
                                 "document.querySelector('#add-job').disabled"))
        self.observe("approved route queued", lambda s, p: len(s["queue"]) == 1)
        self.click('#jobs [data-command="arm"]')
        moving = self.observe("Nav2 walking with firmware feedback", lambda s, p: s["run_id"]
                              and s["nav2"]["active"] and p["state"] == "WALKING" and p["speed_mps"] > .02
                              and any(s["robot"]["command"]), 30)
        self.run_id = moving["run_id"]
        assert physics(moving)["seq"] > physics(initial)["seq"]
        self.displayed(True)
        self.shot("walking")
        self.click("#manual-tab")
        wait_for(lambda: self.js("return document.querySelector('#sensor-details').offsetWidth > 0"))
        wait_for(lambda: self.js("return document.querySelector('#mapname').textContent.includes('평면 지도') && "
                                 "parseFloat(document.querySelector('#physics-speed').textContent) > .20"))
        self.shot("telemetry")
        self.click('nav [data-tab="jobs"]')
        self.observe("inspection recorded", lambda s, p: s["session"]["owner"] and any(
            e["run_id"] == self.run_id and e["kind"] in ("NORMAL", "INCIDENT")
            and e["detail"]["inspection"]["source"] == "SIM_PANEL" for e in s["events"]), 100)
        # Even if another goal has already been sent, releasing the owner must
        # withdraw it and a zero command alone cannot pass the support check.
        self.session_dialog()
        stopped = self.observe("released, command zero and physical support", lambda s, p:
                               not s["session"]["owner"] and not s["nav2"]["active"] and not any(s["robot"]["command"])
                               and s["nav2"]["motion_stopped"] and p["stopped"], 20)
        self.displayed(False)
        self.shot("supported")
        report = local(self.port, "/api/report/" + self.run_id)
        assert report["run"]["id"] == self.run_id and report["run"]["provenance"]["control"].startswith("M26-")
        assert any(v["result"] in ("NORMAL", "INCIDENT") for v in report["visits"])
        assert physics(stopped)["seq"] > physics(moving)["seq"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8826)
    parser.add_argument("--driver", type=int, default=19246)
    parser.add_argument("--output", type=Path, required=True)
    if not __debug__:
        parser.error("assertions required")
    browser = PhysicsBrowser(parser.parse_args())
    passed = False
    try:
        browser.run()
        passed = True
    except Exception:
        browser.shot("failure")
        raise
    finally:
        try:
            browser.call("", method="DELETE")
        finally:
            result = dict(passed=passed, sim_only=True, run_id=browser.run_id, events=browser.observations)
            (browser.output / "browser.json").write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n")
