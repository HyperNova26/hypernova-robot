#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Firefox F14/F19 trial on a fresh localhost M25 --serve sensor simulator."""
import argparse
import base64
import hashlib
from http.client import HTTPConnection
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import subprocess
import sys
import threading
import time
import unicodedata

from pilot_browser import Browser, local, wait_for

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim"))
from trials.sim_http_trial import Trial


class Link(BaseHTTPRequestHandler):
    """Drop browser traffic on a private loopback link, including all heartbeats."""

    def log_message(self, *args):
        pass

    def do_GET(self):
        host = f"127.0.0.1:{self.server.server_port}"
        origin = self.headers.get("Origin")
        if (self.headers.get("Host") != host or self.path[:1] != "/" or self.path.startswith("//")
                or origin not in (None, "http://" + host)
                or (self.command == "POST" and (not origin or self.headers.get_content_type() != "application/json"))):
            self.send_error(403)
            return
        if self.server.offline.is_set():
            self.server.dropped.set()
            self.close_connection = True
            return
        size = int(self.headers.get("Content-Length", "0"))
        if not 0 <= size <= 131072:
            self.send_error(400)
            return
        headers = {"X-HN-Session": self.headers.get("X-HN-Session", "")}
        if self.command == "POST":
            headers.update({"Origin": f"http://127.0.0.1:{self.server.upstream}", "Content-Type": "application/json"})
        conn = HTTPConnection("127.0.0.1", self.server.upstream, timeout=6)
        try:
            conn.request(self.command, self.path, self.rfile.read(size) if size else None, headers)
            response = conn.getresponse()
            data = response.read()
            if self.server.offline.is_set():
                self.close_connection = True
                return
            self.send_response(response.status)
            for name in ("Content-Type", "Content-Length", "Cache-Control", "X-Content-Type-Options",
                         "Content-Security-Policy"):
                self.send_header(name, response.getheader(name))
            self.end_headers()
            self.wfile.write(data)
        finally:
            conn.close()

    do_POST = do_GET


def compact(text):
    # Firefox can emit the middle-dot separator as a glyph without a
    # Unicode mapping. Preserve words, IDs and their ordering exactly.
    return "".join(unicodedata.normalize("NFKC", text).replace("·", "").split())


class Handoff(Browser):
    def __init__(self, args):
        self.port, self.driver, self.output = args.port, args.driver, args.output
        self.output.mkdir(parents=True, exist_ok=True)
        self.observations = []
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

    def visible(self, condition):
        wait_for(lambda: self.js("return " + condition))

    def record(self, name, **data):
        print("PASS", name, flush=True)
        self.observations.append(dict(name=name, **data))

    def write(self, name, data):
        (self.output/name).write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False)+"\n")

    def wait_state(self, check, timeout=30):
        def current():
            state = self.state()
            return state if check(state) else None
        return wait_for(current, timeout)

    def claim(self):
        self.click("#session")
        self.js("document.querySelector('#operator').value='M33 SIM'")
        self.click('#modal-actions button[value="ok"]')
        self.visible("document.querySelector('#session').textContent.includes('반납')")

    def start(self, route):
        self.js("""const route=document.querySelector('#route');
            route.value=arguments[0]; route.dispatchEvent(new Event('change'));""", str(route))
        self.click("#add-job")
        self.visible("""document.querySelector('#count').textContent === '1' &&
                        !document.querySelector('#add-job').disabled""")
        self.click('#jobs [data-command="arm"]')
        active = self.wait_state(lambda s: s["run_id"] and s["nav2"]["active"])
        assert active["runs"][0]["route_id"] == route
        return active["run_id"]

    def ack(self, event_id, note):
        self.click(f'#events [data-op="ack"][data-id="{event_id}"]')
        self.js("document.querySelector('#note').value = arguments[0]", note)
        self.click('#modal-actions button[value="ok"]')
        self.visible("document.querySelector('#notice').textContent === ''")
        ack = local(self.port, "/api/events?after=" + str(event_id-1))[0]
        assert ack["id"] == event_id and ack["ack_by"] == "M33 SIM" and ack["note"] == note
        assert ack["ack_at"] >= ack["at"]

    def print_check(self, report, unknown):
        self.js("window.print = () => {}")
        self.click('#report [data-op="pdf"]')
        self.visible("document.querySelector('#print img')?.naturalWidth > 0")
        screen, printed = self.js("""return ['#report','#print'].map(root => [...document.querySelectorAll(
            root+' .unfinished p')].map(p=>p.textContent));""")
        assert screen == printed == [f"W1 · 미확인 · 영상 누락 · #{unknown}", "W2 · 미방문 · 조기 귀환",
                                     "HOME · 계획 귀환 구간 대체 · 조기 귀환"], screen
        self.js("document.querySelector('#report .unfinished').scrollIntoView({block:'center'})")
        self.shot("early-return")
        pdf = base64.b64decode(self.call("/print", {"background": True}), validate=True)
        assert pdf.startswith(b"%PDF-") and pdf.rstrip().endswith(b"%%EOF")
        path = self.output/"handoff.pdf"
        path.write_bytes(pdf)
        text = subprocess.check_output(["pdftotext", str(path), "-"]).decode()
        (self.output/"handoff.txt").write_text(text)
        for value in (*screen, report["run"]["id"], "종료·보류 사유 조기 귀환", "영상 누락 재점검"):
            assert compact(value) in compact(text), value
        self.record("early return screen, print article and extracted PDF", run=report["run"]["id"],
                    unknown=unknown, rows=screen, sha256=hashlib.sha256(pdf).hexdigest())

    def outage(self, link, old, run):
        self.click('nav [data-tab="history"]')
        self.click(f'[data-op="report"][data-id="{old}"]')
        self.visible("!document.querySelector('#playback').hidden")
        self.wait_state(lambda s: s["phase"] == "NAV" and s["nav2"]["goal"] == "W2", 45)
        self.click("#play")
        self.visible("document.querySelector('#play').textContent === '멈춤'")
        before = self.wait_state(lambda s: s["phase"] == "INSPECT" and s["goal"]["name"] == "W2")
        assert before["run_id"] == run and not any(e["kind"] == "INCIDENT" for e in before["events"])
        link.offline.set()
        try:
            assert link.dropped.wait(1)
            self.visible("document.querySelector('#link').textContent.includes('끊김')")
            disconnected = self.wait_state(lambda s: not s["session"]["owner"] and s["nav2"]["motion_stopped"])
            assert disconnected["reason"] == "DISCONNECTED" and disconnected["queue_state"] == "HELD"
            assert not disconnected["nav2"]["active"] and not any(disconnected["robot"]["command"])
            incident, = [e for e in disconnected["events"] if e["kind"] == "INCIDENT"]
            assert incident["run_id"] == run and incident["id"] > before["events"][-1]["id"]
            assert not incident["ack_by"] and incident["detail"]["name"] == "W2"
            panel = incident["detail"]["inspection"]
            assert before["now"] < panel["captured_at"] <= incident["at"] <= disconnected["now"]
            assert panel["source"] == "SIM_PANEL" and panel["result"] == "INCIDENT"
            assert self.js("return document.querySelector('#notice').textContent") == ""
            self.shot("offline")
        finally:
            link.offline.clear()
        key = incident["id"]
        self.visible(f"""document.querySelector('#notice').textContent === '1' &&
            document.querySelector('#warning').textContent.includes('기록 재생 중 · 현재 경보 · #{key} · W2') &&
            document.querySelector('#sensor-summary').textContent.includes('기록 위치 · 현재 센서') &&
            document.querySelector('#play').textContent === '멈춤'""")
        n = self.js("return +document.querySelector('#scrub').value")
        time.sleep(.55)
        assert self.js("""return document.querySelector('#report').textContent.includes(arguments[0]) &&
            document.querySelector('#warning').offsetWidth>0 && +document.querySelector('#scrub').value>arguments[1] &&
            document.querySelectorAll('#events [data-op="jump"][data-id="'+arguments[2]+'"]').length === 1 &&
            document.querySelector('#notice').textContent === '1'""", old, n, key)
        self.shot("alarm-replay")
        self.record("new image alarm recovered once during an earlier replay", run=run, replay=old,
                    event_id=key, captured=panel["captured_at"], prior=before["now"], disconnected=disconnected["now"])
        self.claim()
        self.click(f'#events [data-op="jump"][data-id="{key}"]')
        self.visible(f"document.querySelector('#report').textContent.includes('{panel['sha256']}')")
        pixels = bytes(self.js("""const image = [...document.querySelectorAll('#report .panel-proof')].find(
            el=>el.textContent.includes(arguments[0])).querySelector('img');
            const c = document.createElement('canvas'); c.width = c.height = 16;
            const ctx=c.getContext('2d'); ctx.drawImage(image,0,0);
            return Array.from(ctx.getImageData(0,0,16,16).data).filter((v,i)=>i%4===0);""", panel["sha256"]))
        assert pixels == base64.b64decode(panel["pixels_b64"], validate=True)
        assert hashlib.sha256(pixels).hexdigest() == panel["sha256"]
        self.ack(key, "경고등 현장 확인 요청")
        s = self.state()
        assert s["run_id"] == run and s["queue_state"] == "HELD" and s["reason"] == "DISCONNECTED"
        assert s["nav2"]["motion_stopped"] and not s["nav2"]["active"] and not any(s["robot"]["command"])
        report = local(self.port, "/api/report/"+run)
        self.write("disconnected.json", report)
        assert sum(e["kind"] == "INCIDENT" for e in report["events"]) == 1
        self.record("camera pixels and operator note verified without rearming", run=run, event_id=key,
                    sha256=panel["sha256"], reason=s["reason"])

    def run(self, link):
        # Save through the standard operator API. Only the seeded route has
        # virtual targets. This extra W1 receives no pixels, not a fake verdict.
        setup = Trial(f"http://127.0.0.1:{self.port}")
        default = setup.claim()["routes"][0]["id"]
        route = setup.command("save", name="전정대 조기 귀환", points=[
            dict(name="W1", x=-45.46, y=120.21, inspect=True),
            dict(name="W2", x=-43.56, y=118.61, inspect=True)])
        setup.command("approve", **route)
        setup.api("release", {})
        self.call("/window/rect", {"width": 1480, "height": 1110})
        self.call("/url", {"url": f"http://127.0.0.1:{link.server_port}/"})
        self.visible("document.querySelectorAll('#route option').length === 2")
        self.claim()
        run = self.start(route["route_id"])
        held = self.wait_state(lambda s: s["reason"] == "INSPECTION_UNKNOWN" and s["nav2"]["motion_stopped"])
        unknown, = [e for e in held["events"] if e["kind"] == "UNKNOWN"]
        assert unknown["run_id"] == run
        self.click('nav [data-tab="history"]')
        self.ack(unknown["id"], "영상 누락 재점검")
        assert self.state()["reason"] == "INSPECTION_UNKNOWN"
        self.click('nav [data-tab="jobs"]')
        self.click('#jobs [data-command="return"]')
        self.wait_state(lambda s: not s["run_id"] and s["nav2"]["motion_stopped"], 40)
        early = local(self.port, "/api/report/" + run)
        self.write("early.json", early)
        assert early["run"]["status"] == "CANCELED" and early["run"]["reason"] == "EARLY_RETURN"
        assert early["missed"] == ["W1", "W2", "HOME"]
        assert [p["status"] for p in early["unfinished"]] == ["UNCONFIRMED", "UNVISITED", "RETURN_SUBSTITUTED"]
        self.click('nav [data-tab="history"]')
        self.click(f'[data-op="report"][data-id="{run}"]')
        self.print_check(early, unknown["id"])
        self.click('nav [data-tab="jobs"]')
        self.outage(link, run, self.start(default))
        self.click("#session")
        self.click('#modal-actions button[value="ok"]')
        self.wait_state(lambda s: not s["session"]["owner"] and s["nav2"]["motion_stopped"])


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--port", type=int, default=8825)
    cli.add_argument("--driver", type=int, default=19258)
    cli.add_argument("--output", required=True, type=Path)
    if not __debug__:
        cli.error("assertions required")
    args = cli.parse_args()
    with ThreadingHTTPServer(("127.0.0.1", 0), Link) as link:
        link.upstream = args.port
        link.offline, link.dropped = threading.Event(), threading.Event()
        threading.Thread(target=link.serve_forever, daemon=True).start()
        browser = Handoff(args)
        passed = False
        try:
            browser.run(link)
            passed = True
        except Exception:
            browser.shot("failure")
            raise
        finally:
            link.shutdown()
            browser.call("", method="DELETE")
            browser.write("handoff.json", dict(passed=passed, simulation_only=True, hardware_approved=False,
                                               events=browser.observations))
