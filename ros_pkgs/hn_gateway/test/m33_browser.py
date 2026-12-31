#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Firefox exercise on an unused --m33 pilot --serve console and local WebDriver."""
import argparse
import json
from pathlib import Path

from m24_browser import Browser, local, wait_for


class PilotBrowser(Browser):
    def run(self):
        self.call("/window/rect", {"width": 1440, "height": 980})
        self.call("/url", {"url": f"http://127.0.0.1:{self.port}/"})
        wait_for(lambda: self.js("return document.body.dataset.teleop === 'true'"))
        self.click("#session")
        self.click('#modal-actions button[value="ok"]')
        self.observe("claim", lambda s: s["session"]["owner"] and s["camera"]["fresh"])
        self.click("#add-job")
        self.observe("queued", lambda s: len(s["queue"]) == 1)
        self.shot("station")
        self.click('#jobs [data-command="arm"]')
        first = self.observe("walking", lambda s: s["nav2"]["active"] and s["robot"]["speed"] > .05, 20)
        self.click("#manual-tab")
        wait_for(lambda: self.js('return +document.querySelector("#view").dataset.step > 0'))
        self.click('#manual-tools [data-command="pause"]')
        self.observe("paused", lambda s: s["teleop"]["ready"] and s["nav2"]["motion_stopped"], 15)
        self.click("#enable")
        self.observe("manual-ready", lambda s: s["teleop"]["fresh"])
        wait_for(lambda: self.js('return document.querySelectorAll("[data-v]:enabled").length===6'))
        def frame():
            return self.js("""
                const view=document.querySelector('#view'), bytes=view.getContext("2d").getImageData(0,0,640,312).data;
                const seen=new Set();
                for(let i=0;i<bytes.length;i+=104) seen.add(bytes[i]);
                return {step:+view.dataset.step, levels:seen.size, caption:document.querySelector("#camera").textContent,
                  observation:document.querySelector("#observation").textContent};
            """)
        before = frame()
        self.key(True)
        try:
            active = self.observe("forward", lambda s: s["teleop"]["active"] and s["robot"]["vx"] > .4)
            assert active["run_id"] == first["run_id"] and active["queue_state"] == "HELD"
            self.observe("moving", lambda s: s["nav2"]["clock_s"] >= active["nav2"]["clock_s"]+.42
                         and s["teleop"]["active"])
            after = frame()
            assert after["step"] > before["step"] > 0 and after["levels"] > 12
            assert "모의 전방 영상" in after["caption"] and "M1 관측" in after["observation"]
            self.shot("camera")
        finally:
            self.key(False)
        self.observe("released", lambda s: s["detour"] and s["nav2"]["motion_stopped"]
                     and not s["teleop"]["generation"], 18)
        self.click('nav [data-tab="jobs"]')
        wait_for(lambda: self.js('return !document.querySelector("#review").hidden'))
        self.shot("rejoin")
        self.click("#resume")
        assert self.state()["phase"] == "HELD"
        self.click('#modal-actions button[value="ok"]')
        self.observe("resumed", lambda s: s["nav2"]["active"] and s["run_id"] == first["run_id"]
                     and s["attempt"] == 2, 15)
        self.observe("returned", lambda s: not s["run_id"] and s["nav2"]["motion_stopped"], 45)
        report = local(self.port, "/api/report/" + first["run_id"])
        assert report["run"]["status"] == "SUCCEEDED" and not report["missed"]
        assert [v["name"] for v in report["visits"]] == ["W1", "HOME"]
        self.click("#session")
        self.click('#modal-actions button[value="ok"]')
        self.observe("signed-out", lambda s: not s["session"]["owner"])
        return [before, after]


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--port", type=int, default=8833)
    cli.add_argument("--driver", type=int, default=19252)
    cli.add_argument("--output", required=True, type=Path)
    args = cli.parse_args()
    if not __debug__:
        cli.error("assertions required")
    browser = PilotBrowser(args)
    result = dict(passed=False, hardware_approved=False, simulation_only=True)
    try:
        result.update(frames=browser.run(), passed=True)
    except Exception:
        browser.shot("failure")
        raise
    finally:
        browser.call("", method="DELETE")
        (args.output/"browser.json").write_text(
            json.dumps(dict(result,events=browser.observations), ensure_ascii=False, indent=2)+"\n")
