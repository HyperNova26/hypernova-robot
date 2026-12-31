#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Read-only Firefox witness for the two live --m27-1 motor fault trials."""
import argparse
import json
from pathlib import Path
import re

from m24_browser import Browser, local, wait_for


def server(folder):
    log = folder / "web.log"
    if log.is_file():
        match = re.search(r"^HYPER SIM .*http://127\.0\.0\.1:([0-9]+)/$", log.read_text(), re.M)
        if match:
            return int(match[1])


def observe(browser, folder):
    catch = folder.name == "crc_support"
    port = wait_for(lambda: server(folder), timeout=300)
    browser.port = port
    browser.call("/url", {"url": f"http://127.0.0.1:{port}/"})
    expected = "모의 지지 확인" if catch else "지지 실패"
    wait_for(lambda: browser.js("""
        const e = document.querySelector('#physics-state');
        return e?.offsetWidth && e.textContent.includes(arguments[0]);
    """, expected), timeout=18)
    html = browser.js("""
        const el = id => document.getElementById(id);
        return {state:el("physics-state").textContent, color:el("physics-state").className,
                axes:el("physics-axes").textContent, seq:el("physics-seq").textContent,
                brake:el("physics-brake").textContent, warning:el("warning").textContent,
                locked:el("add-job").disabled && el("scenario").disabled};
    """)
    s = browser.state()
    browser.shot(folder.name)
    nav = s["nav2"]
    o = nav["stop_observation"]
    assert s["mode"] == "SIM" and s["reason"] == "MOTOR_CRC" and s["queue_state"] == "HELD"
    assert not nav["ready"] and not nav["motion_stopped"] and not o["restart_allowed"]
    assert o["passive_model"] == catch and o["state"] == ("SUPPORTED" if catch else "UNSAFE")
    assert html["state"] == expected+" · 재출발 금지" and html["color"] == "bad"
    assert html["locked"] and "CRC" in html["warning"] and " · 0/12축" in html["axes"]
    assert html["seq"] == f'수락 {o["accepted"]} · 12축 확인 {o["confirmed"]}'
    assert html["brake"] == "제동 응답 12/12 · 가상 관절 지지 장치 " + ("적용" if catch else "없음")
    print("PASS", folder.name, html["state"], s["run_id"], flush=True)
    return dict(run=s["run_id"], observation=o, shown=html)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--work", type=Path, required=True)
    cli.add_argument("--driver", type=int, required=True)
    args = cli.parse_args()
    if not __debug__ or not args.work.is_dir() or not 0 < args.driver <= 65535:
        cli.error("use an active SIM work directory and a local driver")
    output = args.work / "fault-browser"
    output.mkdir()
    options = {"args": ["-headless"], "prefs": {"network.captive-portal-service.enabled": False,
        "network.connectivity-service.enabled": False, "app.update.auto": False}}
    caps = {"browserName": "firefox", "moz:firefoxOptions": options}
    class Witness(Browser):
        def __init__(self):
            self.driver, self.output = args.driver, output
            token = local(self.driver, "/session", {"capabilities": {"alwaysMatch": caps}})
            self.session = "/session/" + token["value"]["sessionId"]

    witness = Witness()
    try:
        witness.call("/window/rect", {"width": 1520, "height": 1080})
        for case in ("crc", "crc_support"):
            result = observe(witness, args.work/case)
            (output/(case+".json")).write_text(json.dumps(result, ensure_ascii=False, indent=2)+"\n")
    except Exception:
        witness.shot("failure")
        raise
    finally:
        witness.call("", method="DELETE")
