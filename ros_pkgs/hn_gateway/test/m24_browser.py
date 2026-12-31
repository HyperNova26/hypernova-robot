#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Firefox acceptance test for a fresh local M24 --serve simulator. No third-party packages."""
import argparse
import base64
import json
from pathlib import Path
import time
import urllib.error
import urllib.request


def local(port, path, body=None, method=None):
    request = urllib.request.Request(f"http://127.0.0.1:{port}{path}",
                                     None if body is None else json.dumps(body).encode(),
                                     {"Content-Type": "application/json"}, method=method)
    try:
        with urllib.request.urlopen(request, timeout=20) as response:
            return json.load(response)
    except urllib.error.HTTPError as exc:
        raise RuntimeError(exc.read()[:300]) from exc


def wait_for(predicate, timeout=10):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        found = predicate()
        if found:
            return found
        time.sleep(.06)
    raise TimeoutError(f"condition at line {predicate.__code__.co_firstlineno} not met")


class Browser:
    def __init__(self, args):
        self.port, self.driver, self.output = args.port, args.driver, args.output
        self.output.mkdir(parents=True, exist_ok=True)
        self.observations = []
        s = self.state()
        if (s["mode"] != "SIM" or not s.get("teleop", {}).get("enabled") or s["queue"]
                or s["session"]["owner"] or len(s["routes"]) != 2):
            raise ValueError("Expected fresh --m24 --serve SIM, seeded routes, no users or jobs.")
        capabilities = {"browserName": "firefox", "moz:firefoxOptions": {"args": ["-headless"]}}
        identity = local(self.driver, "/session", {"capabilities": {"alwaysMatch": capabilities}})
        self.session = "/session/" + identity["value"]["sessionId"]

    def state(self):
        # Observe from a separate unauthenticated HTTP client. It cannot renew the browser lease.
        return local(self.port, "/api/state")

    def call(self, endpoint, body=None, method=None):
        return local(self.driver, self.session + endpoint, body, method)["value"]

    def js(self, script, *args):
        return self.call("/execute/sync", {"script": script, "args": args})

    def click(self, selector):
        wait_for(lambda: self.js(
            "let b=document.querySelector(arguments[0]);return !!b?.offsetWidth && !b.disabled", selector))
        element = self.call("/element", {"using": "css selector", "value": selector})
        self.call("/element/" + next(iter(element.values())) + "/click", {})

    def mobile(self):
        self.call("/window/rect", {"width": 412, "height": 915})
        wait_for(lambda: self.js("return innerWidth < 830 && "
                                 "document.getElementById('scene').clientWidth <= innerWidth"))
        self.js("window.scrollTo(0,0)")
        time.sleep(.35)
        assert self.js("return document.documentElement.scrollWidth <= innerWidth")
        self.shot("mobile-scene")
        self.js("document.getElementById('manual-tools').scrollIntoView({block:'center'})")
        wait_for(lambda: self.js("return document.getElementById('enable').getBoundingClientRect().top < innerHeight"))
        self.shot("mobile-control")
        self.call("/window/rect", {"width": 1440, "height": 980})
        self.js("window.scrollTo(0,0)")
        wait_for(lambda: self.js("return document.getElementById('scene').width > 800"))

    def shot(self, name):
        (self.output / (name + ".png")).write_bytes(base64.b64decode(self.call("/screenshot")))

    def key(self, down):
        action = {"type": "keyDown" if down else "keyUp", "value": "w"}
        self.call("/actions", {"actions": [{"id": "operator", "type": "key", "actions": [action]}]})

    def observe(self, event, predicate, timeout=10):
        def check():
            s = self.state()
            return s if predicate(s) else None
        s = wait_for(check, timeout)
        self.observations.append(dict(event=event, run=s["run_id"], phase=s["phase"], queue=s["queue_state"],
                                      teleop=s["teleop"], stopped=s["nav2"]["stopped"],
                                      pose=[s["robot"][k] for k in ("x", "y", "yaw")], vx=s["robot"]["vx"]))
        print("PASS", event, flush=True)
        return s

    def run(self):
        self.call("/window/rect", {"width": 1440, "height": 980})
        self.call("/url", {"url": f"http://127.0.0.1:{self.port}/"})
        wait_for(lambda: self.js("return document.body.dataset.teleop === 'true'"))
        self.click("#manual-tab")
        self.mobile()
        self.click("#fit")
        assert self.js("return document.getElementById('scene').hidden")
        self.click("#perspective")
        assert self.js("return !document.getElementById('scene').hidden")
        self.click('nav [data-tab="jobs"]')
        self.click("#session")
        self.click('#modal-actions button[value="ok"]')
        self.observe("claim", lambda s: s["session"]["owner"])
        for i, title in enumerate(("전정대", "도서관"), start=1):
            self.js("""const route = document.querySelector('#route');
                const option = [...route.options].find(o => o.text.includes(arguments[0]));
                route.value = option.value; route.dispatchEvent(new Event('change'));""", title)
            self.click("#add-job")
            self.observe("queued-" + title, lambda s: len(s["queue"]) == i and title in s["queue"][-1]["name"])
            # The observer can see a committed job while Firefox is still waiting
            # for the command response and its updated queue version.
            wait_for(lambda: self.js("""
                const last = document.querySelector('#queue .item:last-child b');
                return Number(document.querySelector('#count').textContent) === arguments[0]
                    && last?.textContent.includes(arguments[1])
                    && !document.querySelector('#add-job').disabled;
            """, i, title))
        self.shot("queue")
        self.click('#jobs [data-command="arm"]')
        first = self.observe("auto", lambda s: s["nav2"]["active"] and s["robot"]["speed"] > .05, 18)
        self.click("#manual-tab")
        wait_for(lambda: self.js("return !document.querySelector('#scene').hidden && "
                                 "document.querySelector('#scene').width > 400"))
        assert self.js("return document.getElementById('enable').disabled")
        self.shot("patrol")
        self.click('#manual-tools [data-command="pause"]')
        previous = 0
        for action in ("keyup", "tab"):
            self.observe("held-" + action, lambda s: s["teleop"]["ready"] and s["nav2"]["stopped"])
            self.click("#enable")
            self.observe("fresh-" + action, lambda s: s["teleop"]["fresh"])
            wait_for(lambda: self.js('return !document.querySelector("[data-key=ArrowUp]").disabled'))
            self.key(True)
            live = self.observe("forward-" + action, lambda s: s["teleop"]["active"] and s["robot"]["vx"] > .4)
            assert live["teleop"]["generation"] > previous
            previous = live["teleop"]["generation"]
            if action == "tab":
                self.click('nav [data-tab="jobs"]')
            else:
                wait_for(lambda: self.js("return document.getElementById('manual-badge').textContent === '이동 중'"))
                self.shot("manual")
            self.key(False)
            held = self.observe("stopped-" + action, lambda s: s["nav2"]["stopped"] and not s["teleop"]["generation"])
            assert held["queue_state"] == "HELD" and held["run_id"] == first["run_id"]
            if action == "keyup":
                self.key(True)
                time.sleep(.25)
                self.key(False)
                s = self.state()
                assert not s["teleop"]["generation"] and s["nav2"]["stopped"]
                self.shot("released")
        self.click('#jobs [data-command="resume"]')
        self.observe("resumed", lambda s: s["run_id"] == first["run_id"] and s["nav2"]["active"], 15)
        self.click("#session")
        self.click('#modal-actions button[value="ok"]')
        self.observe("released-owner", lambda s: not s["session"]["owner"] and s["nav2"]["stopped"])
        self.shot("final")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8824)
    parser.add_argument("--driver", type=int, default=19244, help="Loopback geckodriver port")
    parser.add_argument("--output", required=True, type=Path)
    if not __debug__:
        parser.error("assertions required")
    browser = Browser(parser.parse_args())
    passed = False
    try:
        browser.run()
        passed = True
    except Exception:
        browser.shot("failure")
        raise
    finally:
        browser.call("", method="DELETE")
        (browser.output / "browser.json").write_text(
            json.dumps({"passed": passed, "events": browser.observations}, ensure_ascii=False, indent=2) + "\n")
