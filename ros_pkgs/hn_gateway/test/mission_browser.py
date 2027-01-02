#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Optional Firefox acceptance on a fresh loopback --m32 --serve console."""
import argparse
import json
import time
from pathlib import Path

from pilot_browser import Browser, local, wait_for


class SystemBrowser(Browser):
    def handoff(self, first):
        self.click('#manual-tools [data-command="pause"]')
        self.observe("paused", lambda s: s["teleop"]["ready"] and s["nav2"]["motion_stopped"], 15)
        self.click("#enable")
        self.observe("manual-ready", lambda s: s["teleop"]["fresh"])
        wait_for(lambda: self.js('return !document.querySelector("[data-key=ArrowUp]").disabled'))
        assert self.js('return [...document.querySelectorAll("[data-v]:enabled")].length === 1')
        self.key(True)
        try:
            live = self.observe("forward", lambda s: s["teleop"]["active"] and s["robot"]["vx"] > .4)
            assert live["run_id"] == first["run_id"] and live["queue_state"] == "HELD"
            time.sleep(.42)
            assert self.state()["teleop"]["active"]
            self.shot("manual")
        finally:
            self.key(False)
        held = self.observe("key-up", lambda s: s["nav2"]["motion_stopped"] and not s["teleop"]["generation"], 15)
        assert held["phase"] == "HELD" and held["run_id"] == first["run_id"]

    def run(self, handoff):
        initial = self.state()
        assert initial["nav2"]["system_sim"] and initial["nav2"]["motion_stopped"]
        assert initial["teleop"]["forward_only"] and all(r["approved"] for r in initial["routes"])
        self.call("/window/rect", {"width": 1440, "height": 980})
        self.call("/url", {"url": f"http://127.0.0.1:{self.port}/"})
        wait_for(lambda: self.js("return document.body.dataset.teleop === 'true'"))
        self.click("#session")
        self.click('#modal-actions button[value="ok"]')
        self.observe("claim", lambda s: s["session"]["owner"])
        for i, route in enumerate(initial["routes"], 1):
            self.js("""const select = document.querySelector('#route');
                select.value = arguments[0]; select.dispatchEvent(new Event('change'));""", str(route["id"]))
            self.click("#add-job")
            self.observe(f"queued-{i}", lambda s: len(s["queue"]) == i and s["queue"][-1]["route_id"] == route["id"])
            wait_for(lambda: self.js("""return +document.querySelector('#count').textContent === arguments[0]
                && !document.querySelector('#add-job').disabled""", i))
        self.shot("queue")
        self.click('#jobs [data-command="arm"]')
        first = self.observe("walking", lambda s: s["nav2"]["active"] and s["robot"]["speed"] > .05, 20)
        self.click("#manual-tab")
        wait_for(lambda: self.js("return document.querySelector('#scene').width > 400"))
        assert self.js("return document.querySelector('#enable').disabled")
        self.shot("walking")
        if handoff:
            self.handoff(first)
        self.click('nav [data-tab="jobs"]')
        if handoff:
            self.click('#jobs [data-command="resume"]')
            self.observe("resumed", lambda s: s["nav2"]["active"] and s["run_id"] == first["run_id"]
                         and s["attempt"] == 2, 15)
        second = self.observe("second", lambda s: s["run_id"] and s["run_id"] != first["run_id"]
                              and s["nav2"]["active"], 50)
        end = self.observe("returned", lambda s: not s["run_id"] and s["nav2"]["motion_stopped"], 50)
        assert not end["queue"] and len(end["runs"]) == 2 and all(r["status"] == "SUCCEEDED" for r in end["runs"])
        self.click('nav [data-tab="history"]')
        self.click(f'[data-op="report"][data-id="{second["run_id"]}"]')
        wait_for(lambda: self.js("""return document.querySelector('#report').textContent
                                   .includes('IF-12·GO 12축 모의 펌웨어')"""))
        assert self.js("return document.querySelector('#report').textContent.includes(arguments[0])", second["run_id"])
        report = local(self.port, "/api/report/" + second["run_id"])
        charge, = report["charges"]
        assert charge["kind"] == "PRE" and charge["separated_at"] and charge["final_soc"] >= charge["required_soc"]
        self.shot("report")
        self.click("#session")
        self.click('#modal-actions button[value="ok"]')
        self.observe("released", lambda s: not s["session"]["owner"])


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--port", type=int, default=8832)
    cli.add_argument("--driver", type=int, default=19252)
    cli.add_argument("--output", required=True, type=Path)
    cli.add_argument("--handoff", action="store_true")
    if not __debug__:
        cli.error("assertions required")
    args = cli.parse_args()
    browser = SystemBrowser(args)
    passed = False
    try:
        browser.run(args.handoff)
        passed = True
    except Exception:
        browser.shot("failure")
        raise
    finally:
        browser.call("", method="DELETE")
        (browser.output/"browser.json").write_text(
            json.dumps(dict(passed=passed, events=browser.observations), ensure_ascii=False, indent=2)+"\n")
