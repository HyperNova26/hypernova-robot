#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M27 Firefox acceptance on a fresh MOCK campus demo or --sim for M25 --serve."""
import argparse
import base64
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import unicodedata

from m24_browser import local, wait_for
from m25_browser import SensorBrowser


class Handover(SensorBrowser):
    def __init__(self, args):
        self.sim = args.sim
        self.pdf = {"generated": False, "text_verified": False}
        if self.sim:
            super().__init__(args)
            return
        self.port, self.driver, self.output = args.port, args.driver, args.output
        self.output.mkdir(parents=True, exist_ok=True)
        self.observations, self.run_id = [], None
        s = self.state()
        if (s["mode"] != "MOCK" or s["queue_state"] != "DISARMED" or s["session"]["owner"]
                or s["queue"] or s["runs"] or len(s["routes"]) != 2 or s["session"]["speed"] != 1
                or s["station"] != [-48.46, 119.61] or "전정대" not in s["routes"][0]["name"]):
            raise ValueError("Expected fresh MOCK --demo --map .../nav2_v3 --speed 1")
        self.station = s["station"]
        options = {"args": ["-headless"], "prefs": {
            "network.captive-portal-service.enabled": False, "network.connectivity-service.enabled": False,
            "datareporting.healthreport.uploadEnabled": False, "app.update.auto": False}}
        caps = {"browserName": "firefox", "moz:firefoxOptions": options}
        session = local(self.driver, "/session", {"capabilities": {"alwaysMatch": caps}})
        self.session = "/session/" + session["value"]["sessionId"]

    def passed(self, name, **details):
        self.observations.append(dict(name=name, **details))
        print("PASS", name, flush=True)

    def visible(self, condition):
        wait_for(lambda: self.js("return " + condition))

    def inject(self, value):
        assert not self.sim
        self.click("#scenario")
        assert self.js("""const f = document.querySelector('#fault');
            f.value = arguments[0]; return f.value;""", value) == value
        self.click('#modal-actions button[value="ok"]')

    def map_check(self):
        # MOCK has a tilted 2D grid only. Check the station pin in both projections
        # against the known robot centre, without invoking the map's projection code.
        self.click("#track")
        marks = []
        for tilt in (False, True):
            if tilt:
                self.click("#tilt")
                self.visible("document.querySelector('#tilt').getAttribute('aria-pressed') === 'true'")
            mark = self.js("""
                const c=document.querySelector('#map'), r=c.width/c.clientWidth;
                const ctx=c.getContext('2d'), data=ctx.getImageData(0,0,c.width,c.height).data;
                let x=0, y=0, count=0;
                // The 3 m translucent range circle is drawn over the station
                // label. Allow rounding around the composited teal colour.
                for (let i=0; i<data.length; i+=4) {
                  if (Math.abs(data[i]-24)<4 && Math.abs(data[i+1]-80)<4 && Math.abs(data[i+2]-78)<4) {
                    x+=(i/4)%c.width; y+=Math.floor(i/4/c.width); count++;
                  }
                }
                return {count, dx:(x/count+.5-c.width/2)/r, dy:(y/count+.5-c.height/2)/r,
                        coords:document.querySelector('#coords').textContent};
            """)
            assert mark["coords"] == "-48.46, 119.61 m" and mark["count"] > 100, mark
            assert abs(mark["dx"]) < 3 and abs(mark["dy"]-33) < 3, mark
            marks.append(mark)
            self.shot("tilted" if tilt else "plan")
        self.click("#tilt")
        self.click("#fit")
        self.passed("station on flat and tilted maps", station=self.station, projections=marks)

    def run(self):
        self.call("/window/rect", {"width": 1480, "height": 1110})
        self.call("/url", {"url": f"http://127.0.0.1:{self.port}/"})
        if self.sim:
            self.visible("""document.querySelector('#mode').textContent.includes('SIM') &&
                            !document.querySelector('#sensor-summary').hidden""")
        else:
            self.visible("""document.querySelector('#mode').textContent.includes('MOCK') &&
                            document.querySelector('#coords').textContent.includes('119.61')""")
            self.map_check()
        self.click("#session")
        self.click('#modal-actions button[value="ok"]')
        if not self.sim:
            self.visible("!document.querySelector('#scenario').disabled")
            self.inject("incident")
        self.visible("""!document.querySelector('#add-job').disabled &&
                        document.querySelector('#route option:checked').textContent.includes('전정대')""")
        self.click("#add-job")
        self.visible("""document.querySelector('#count').textContent === '1' &&
                        !document.querySelector('#add-job').disabled""")
        self.click('#jobs [data-command="arm"]')
        self.run_id = wait_for(lambda: self.state()["run_id"])
        if self.sim:
            self.observe("W1 inspected and W2 underway", lambda s: self.visit(s, "W1", "NORMAL")
                         and s["nav2"]["goal"] == "W2" and s["nav2"]["active"] and s["robot"]["speed"] > .05, 45)
            assert self.js("return document.querySelector('#scenario').disabled")
        else:
            wait_for(lambda: self.js("return document.querySelector('#notice').textContent === '1'"), 35)
        self.click('#jobs [data-command="return"]')
        wait_for(lambda: not self.state()["run_id"], 50 if self.sim else 35)
        s = self.state()
        assert s["robot"]["stopped"] and s["session"]["owner"] and not any(s["robot"]["command"])
        if self.sim:
            assert s["nav2"]["motion_stopped"] and not s["nav2"]["active"]
        report = local(self.port, "/api/report/" + self.run_id)
        (self.output/"report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n")
        run = report["run"]
        assert run["id"] == self.run_id and run["provenance"]["mode"] == ("SIM" if self.sim else "MOCK")
        assert run["status"] == "CANCELED" and run["reason"] == "EARLY_RETURN"
        result = "NORMAL" if self.sim else "INCIDENT"
        assert [(v["name"], v["result"]) for v in report["visits"]] == [("W1", result)]
        assert report["missed"] == ["W2", "HOME"]
        incident, = [e for e in report["events"] if e["kind"] == result]
        assert incident["detail"]["evidence"] == report["visits"][0]["evidence"]
        if self.sim:
            self.passed("early return after W1 inspection", result=result, reason=run["reason"], missed=report["missed"])
        else:
            self.passed("early return after W1 incident", reason=run["reason"], missed=report["missed"])
        self.replay(report, incident)
        self.print_report(report)
        self.click("#live")
        if not self.sim:
            self.inject("clear")
        wait_for(lambda: not self.state()["robot"]["fault"])
        self.click("#session")
        self.click('#modal-actions button[value="ok"]')
        wait_for(lambda: not self.state()["session"]["owner"])
        assert not any(self.state()["robot"]["command"])
        self.passed("released without motion")

    def replay(self, report, incident):
        self.click('nav [data-tab="history"]')
        self.click(f'[data-op="jump"][data-id="{incident["id"]}"]')
        self.visible("!document.querySelector('#playback').hidden && document.querySelector('#sample') !== null")
        idx, sample = next((i, row) for i, row in enumerate(report["samples"]) if row["at"] >= incident["at"])
        assert self.js("return +document.querySelector('#scrub').value") == idx
        assert self.js("return document.querySelector('#index').textContent") == f'{idx+1}/{len(report["samples"])}'
        shown = self.js("return document.querySelector('#sample').textContent")
        assert f'{sample["speed"]:.2f} m/s' in shown
        assert "["+", ".join(f"{v:.2f}" for v in sample["command"])+"]" in shown
        self.passed("inspection cursor matches report sample" if self.sim else "incident cursor matches report sample",
                    event_id=incident["id"], index=idx, sample=shown)
        self.click("#play")
        self.visible(f"+document.querySelector('#scrub').value > {idx}")
        if self.sim:
            self.click("#play")
            self.visible("""document.querySelector('#scenario').disabled &&
                            document.querySelector('#report .panel-proof img')?.naturalWidth === 16""")
            self.js("document.querySelector('#report').scrollIntoView({block:'start'})")
            self.shot("replay")
            self.passed("recorded SIM panel visible, injection locked", live_alert_verified=False)
            return
        self.inject("tilt")
        self.visible("""document.querySelector('#warning').offsetWidth > 0 &&
                        document.querySelector('#warning').textContent.includes('기울어짐') &&
                        document.querySelector('#play').textContent === '멈춤'""")
        assert self.state()["robot"]["fault"] == "TILT"
        self.click("#play")
        self.js("document.querySelector('#report').scrollIntoView({block:'start'})")
        self.shot("replay")
        self.passed("live warning during saved replay", warning=self.js(
            "return document.querySelector('#warning').textContent"))

    def print_report(self, report):
        # Suppress the native print dialog only. The app must create its own
        # print article via the PDF button. WebDriver prints the browser's page.
        self.js("window.print = () => {}")
        self.click('#report [data-op="pdf"]')
        self.visible("document.querySelector('#print img')?.naturalWidth > 0")
        screen, printed = self.js("""
            return ['#report','#print'].map(sel => Array.from(
              document.querySelectorAll(sel+' > h2,'+sel+' > p,'+sel+' > small:not(#sample)'),
              n => n.textContent.trim()));
        """)
        assert screen and screen == printed
        start = printed.index("미점검 지점")+1
        assert printed[start:printed.index("충전 이력")] == report["missed"]
        text = "\n".join(printed)
        assert "종료·보류 사유　조기 귀환" in text and self.run_id in text
        assert "관절 피드백 · 실기 영상　자료 없음" in text
        if self.sim:
            proof = next(e["detail"]["inspection"] for e in report["events"] if e["kind"] == "NORMAL")
            assert proof["sha256"] == hashlib.sha256(base64.b64decode(proof["pixels_b64"])).hexdigest()
            for panel in ("#report", "#print"):
                assert self.js("""return document.querySelector(arguments[0]+' .panel-proof')
                    .textContent.includes(arguments[1])""", panel, proof["sha256"])
        else:
            assert report["visits"][0]["evidence"] in text
        (self.output/"print.txt").write_text(text+"\n")
        (self.output/"rows.json").write_text(json.dumps(printed, ensure_ascii=False, indent=2)+"\n")
        self.passed("screen and print article agree", rows=len(printed))
        try:
            content = self.call("/print", {"background": True})
        except RuntimeError as exc:
            if not any(msg in str(exc).lower() for msg in ("unknown command", "unsupported operation")):
                raise
            self.pdf["unavailable"] = str(exc)
            print("UNVERIFIED WebDriver print", exc, flush=True)
            return
        data = base64.b64decode(content, validate=True)
        assert data.startswith(b"%PDF-") and data.rstrip().endswith(b"%%EOF")
        path = self.output/"handover.pdf"
        path.write_bytes(data)
        self.pdf.update(generated=True, sha256=hashlib.sha256(data).hexdigest())
        if shutil.which("pdftotext"):
            raw = subprocess.check_output(["pdftotext", str(path), "-"]).decode()
            (self.output/"pdf.txt").write_text(raw)
            compact = "".join(unicodedata.normalize("NFKC", raw).split())
            labels = ("SIM", "W1정상", proof["sha256"]) if self.sim else ("MOCK", "W1", "이상사건")
            for label in (*labels, "조기귀환", "미점검지점W2HOME", self.run_id):
                assert label in compact, label
            self.pdf["text_verified"] = True
            self.passed("Firefox PDF run, inspection, reason and missed points agree" if self.sim
                        else "Firefox PDF run, incident, reason and missed points agree")
        else:
            print("UNVERIFIED PDF text, pdftotext missing", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sim", action="store_true", help="Fresh local M25 --serve, no fault injection")
    parser.add_argument("--port", type=int, default=8827)
    parser.add_argument("--driver", type=int, default=19247)
    parser.add_argument("--output", required=True, type=Path)
    if not __debug__:
        parser.error("assertions required")
    browser = Handover(parser.parse_args())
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
            result = dict(passed=passed, mode="SIM" if browser.sim else "MOCK", run_id=browser.run_id,
                          events=browser.observations, pdf=browser.pdf)
            (browser.output/"browser.json").write_text(json.dumps(result, ensure_ascii=False, indent=2)+"\n")
