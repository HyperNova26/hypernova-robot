#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Firefox acceptance for a fresh local M25 --serve SIM and loopback geckodriver."""
import argparse
import base64
import hashlib
import json
from pathlib import Path
import time

from m24_browser import Browser, local, wait_for


class SensorBrowser(Browser):
    """Only Firefox may claim the SIM. All independent HTTP observations are read-only."""

    def __init__(self, args):
        self.port, self.driver, self.output = args.port, args.driver, args.output
        self.output.mkdir(parents=True, exist_ok=True)
        self.observations, self.run_id = [], None
        s = self.state()
        nav = s.get("nav2", {})
        if (s["mode"] != "SIM" or not nav.get("sensors", {}).get("ready") or s.get("teleop")
                or not nav.get("motion_stopped") or not nav.get("ready") or nav.get("active")
                or s["phase"] != "IDLE" or s["queue_state"] != "DISARMED" or s["run_id"]
                or s["session"]["owner"] or s["queue"] or s["runs"] or len(s["routes"]) != 1
                or "전정대" not in s["routes"][0]["name"]):
            raise ValueError("Expected an idle, unclaimed M25 --serve SIM with one campus route.")
        options = {"args": ["-headless"], "prefs": {
            "network.captive-portal-service.enabled": False, "network.connectivity-service.enabled": False,
            "datareporting.healthreport.uploadEnabled": False, "app.update.auto": False}}
        caps = {"browserName": "firefox", "moz:firefoxOptions": options}
        session = local(self.driver, "/session", {"capabilities": {"alwaysMatch": caps}})
        self.session = "/session/" + session["value"]["sessionId"]

    def observe(self, name, predicate, timeout=10, *, released=False):
        def check():
            s = self.state()
            if self.run_id and not released:
                assert s["session"]["owner"] and s["queue_state"] != "HELD", (s["reason"], s["nav2"])
                assert s["run_id"] in (None, self.run_id)
            return s if predicate(s) else None
        s = wait_for(check, timeout)
        self.observations.append(dict(name=name, run=s["run_id"], phase=s["phase"], queue=s["queue_state"],
                                      stopped=s["nav2"]["stopped"], sensors=s["nav2"]["sensors"]))
        print("PASS", name, flush=True)
        return s

    def visible(self, condition):
        wait_for(lambda: self.js("return " + condition))

    def run(self):
        self.call("/window/rect", {"width": 1480, "height": 1110})
        self.call("/url", {"url": f"http://127.0.0.1:{self.port}/"})
        self.visible("""!document.querySelector('#sensor-summary').hidden &&
                        document.querySelector('#manual-tools').hidden &&
                        document.querySelector('#sensor-mode').textContent.includes('지도 정합')""")
        self.observe("SIM-only sensor dashboard", lambda s: s["nav2"]["sensors"]["mode"] == "TRACKING")
        self.click("#session")
        self.click('#modal-actions button[value="ok"]')
        self.observe("owner claimed", lambda s: s["session"]["owner"])
        self.visible("""!document.querySelector('#add-job').disabled &&
                        document.querySelector('#route option').textContent.includes('전정대')""")
        self.click("#add-job")
        self.visible("""document.querySelector('#count').textContent === '1' &&
                        !document.querySelector('#add-job').disabled""")
        self.observe("one campus route queued", lambda s: len(s["queue"]) == 1)
        self.click('#jobs [data-command="arm"]')
        s = self.observe("automatic departure", lambda s: s["run_id"] and s["nav2"]["active"]
                         and s["robot"]["speed"] > .05, 20)
        self.run_id = s["run_id"]
        self.click("#manual-tab")
        self.visible("""document.querySelector('#sensor-details').offsetWidth > 0 &&
                        document.querySelector('#sensor-matches').textContent.includes('개') &&
                        document.querySelector('#sensor-age').textContent.includes('ms')""")
        self.observe("sensor telemetry visible while moving", lambda s: s["robot"]["speed"] > .4
                     and s["nav2"]["sensors"]["matches"] > 0)
        self.shot("sensors")
        self.click('nav [data-tab="jobs"]')
        self.shot("patrol")
        self.observe("W1 normal", lambda s: self.visit(s, "W1", "NORMAL"), 35)
        self.observe("W2 incident live warning", lambda s: self.visit(s, "W2", "INCIDENT"), 35)
        self.visible("""document.querySelector('#notice').textContent === '1' &&
                        document.querySelector('#warning').textContent.includes('이상 사건')""")
        self.shot("alert")
        self.observe("HOME arrived and stopped", lambda s: not s["run_id"] and s["phase"] == "IDLE"
                     and s["nav2"]["motion_stopped"] and s["nav2"]["stopped"], 40)
        report = local(self.port, "/api/report/" + self.run_id)
        assert report["run"]["status"] == "SUCCEEDED" and report["run"]["id"] == self.run_id
        assert report["run"]["provenance"]["control"] == "M25-Sensor-Campus-v3"
        assert [(v["name"], v["result"]) for v in report["visits"]] == [
            ("W1", "NORMAL"), ("W2", "INCIDENT"), ("HOME", "ARRIVED")]
        incident, = [e for e in report["events"] if e["kind"] == "INCIDENT"]
        self.replay(report, incident)
        self.acknowledge(incident)
        self.click("#session")
        self.click('#modal-actions button[value="ok"]')
        self.observe("owner released, zero command", lambda s: not s["session"]["owner"]
                     and s["nav2"]["stopped"] and not s["nav2"]["active"] and not any(s["robot"]["command"]),
                     released=True)

    def visit(self, state, waypoint, result):
        return any(e["run_id"] == self.run_id and e["kind"] == result and e["detail"]["name"] == waypoint
                   for e in state["events"])

    def replay(self, report, incident):
        self.click('nav [data-tab="history"]')
        self.click(f'[data-op="jump"][data-id="{incident["id"]}"]')
        self.visible("""!document.querySelector('#playback').hidden &&
                        document.querySelectorAll('.panel-proof img').length === 2 &&
                        [...document.querySelectorAll('.panel-proof img')].every(i =>
                            i.complete && i.naturalWidth === 16 && i.naturalHeight === 16)""")
        # Read back each rendered image independently of the digest printed beside it.
        pixels = self.js("""return [...document.querySelectorAll('.panel-proof img')].map(i => {
            const canvas = document.createElement('canvas');
            canvas.width = canvas.height = 16;
            const ctx = canvas.getContext('2d');
            ctx.drawImage(i, 0, 0);
            return Array.from(ctx.getImageData(0, 0, 16, 16).data).filter((_, j) => j % 4 === 0);
        })""")
        proofs = [e["detail"]["inspection"] for e in report["events"] if e["kind"] in ("INCIDENT", "NORMAL")]
        assert len(proofs) == len(pixels) == 2
        for p, image in zip(proofs, pixels, strict=True):
            assert p["run_id"] == self.run_id and bytes(image) == base64.b64decode(p["pixels_b64"], validate=True)
            assert hashlib.sha256(bytes(image)).hexdigest() == p["sha256"]
            assert p["sha256"] in self.js("return document.querySelector('#report').textContent")
        self.js("document.querySelector('.panel-proof').scrollIntoView({block:'center'})")
        self.shot("replay")
        self.observe("incident replay and both 16x16 evidence hashes", lambda s: s["nav2"]["stopped"])

    def acknowledge(self, incident):
        note = "M25 모의 점검 · W2 경고등 점등 확인"
        self.click(f'[data-op="ack"][data-id="{incident["id"]}"]')
        self.js("document.querySelector('#note').value = arguments[0]", note)
        self.click('#modal-actions button[value="ok"]')
        self.visible("""document.querySelector('#notice').textContent === '' &&
                        document.querySelector('#report').textContent.includes('경고등 점등 확인')""")
        report = local(self.port, "/api/report/" + self.run_id)
        ack, = [e for e in report["events"] if e["id"] == incident["id"]]
        assert ack["ack_by"] and ack["ack_at"] >= incident["at"] and ack["note"] == note
        self.js("""Array.from(document.querySelectorAll('#report p')).find(e =>
            e.textContent.includes(arguments[0])).scrollIntoView({block:'center'})""", note)
        self.shot("ack")
        self.observe("operator acknowledgement persisted", lambda s: s["nav2"]["stopped"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8825)
    parser.add_argument("--driver", type=int, default=19245, help="Loopback geckodriver port")
    parser.add_argument("--output", required=True, type=Path)
    if not __debug__:
        parser.error("assertions required")
    browser = SensorBrowser(parser.parse_args())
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
