#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Optional Firefox check for a temporary localhost SIM relay. Read-only by default."""
import argparse
from contextlib import contextmanager, suppress
from http.client import HTTPConnection, HTTPSConnection
import json
from pathlib import Path
import socket
import ssl
import subprocess
import tempfile
import time
from urllib.parse import urlsplit


def wait_for(predicate, seconds=12):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        result = predicate()
        if result:
            return result
        time.sleep(.1)
    raise TimeoutError(f"Browser check timed out at line {predicate.__code__.co_firstlineno}")


@contextmanager
def browser(binary, driver):
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]

    def request(path, body=None, method=None):
        conn = HTTPConnection("127.0.0.1", port, timeout=20)
        try:
            data = None if body is None else json.dumps(body)
            conn.request(method or ("POST" if data else "GET"), path, data, {"Content-Type": "application/json"})
            response = conn.getresponse()
            if response.status != 200:
                raise RuntimeError(f"WebDriver HTTP {response.status}")
            return json.load(response)["value"]
        finally:
            conn.close()

    with tempfile.TemporaryDirectory(prefix="hn-sim-browser-") as profile:
        proc = subprocess.Popen([driver, "--host", "127.0.0.1", "--port", str(port), "--profile-root", profile],
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        session = None
        try:
            def ready():
                if proc.poll() is not None:
                    raise RuntimeError("geckodriver exited")
                with suppress(ConnectionRefusedError):
                    return request("/status")["ready"]

            wait_for(ready)
            prefs = {"app.update.enabled": False, "browser.shell.checkDefaultBrowser": False,
                     "network.captive-portal-service.enabled": False, "network.connectivity-service.enabled": False,
                     "network.dns.disablePrefetch": True, "network.prefetch-next": False,
                     "datareporting.healthreport.uploadEnabled": False, "network.proxy.type": 1,
                     "network.proxy.http": "127.0.0.1", "network.proxy.http_port": 1,
                     "network.proxy.ssl": "127.0.0.1", "network.proxy.ssl_port": 1,
                     "network.proxy.no_proxies_on": "127.0.0.1"}
            caps = {"browserName": "firefox", "acceptInsecureCerts": True,
                    "moz:firefoxOptions": {"binary": str(binary), "args": ["-headless"], "prefs": prefs}}
            info = request("/session", {"capabilities": {"alwaysMatch": caps}})
            session = "/session/" + info["sessionId"]
            yield lambda path, body=None: request(session + path, body)
        finally:
            if session:
                with suppress(Exception):
                    request(session, method="DELETE")
            if proc.poll() is None:
                proc.terminate()
                proc.wait(timeout=5)


def check_operator(call, js, element, login):
    """Use real keyboard actions in an idle SIM. Observe the UI, never inject a command via JS."""
    def click(name):
        call(element(name) + "/click", {})

    def key(action):
        call("/actions", {"actions": [{"type": "key", "id": "keyboard",
                                       "actions": [{"type": action, "value": "w"}]}]})

    def sample():
        return js("""
            const text = id => byId(id).textContent;
            return {clock: parseFloat(text('nav-clock')), axes: text('physics-axes'),
                    command: text('nav-command'), speed: parseFloat(text('physics-speed')),
                    stance: text('physics-state'), stopped: text('still'), active: text('nav-active'),
                    manual: text('manual-badge'), session: text('session'), reason: text('manual-state'),
                    locked: document.querySelector('[data-alias="KeyW"]').disabled,
                    frame: Number(byId('view').dataset.step), link: text('link')};
        """)

    def until(predicate, seconds=12):
        def poll():
            current = sample()
            return current if predicate(current) else None

        try:
            return wait_for(poll, seconds)
        except TimeoutError as exc:
            raise RuntimeError(f"Operator UI at line {predicate.__code__.co_firstlineno}: {sample()}") from exc

    def settled(s):
        return (s["link"] == "클라우드 연결" and "12/12축" in s["axes"] and s["locked"]
                and s["manual"] == "입력 잠김" and s["stopped"] == "안정 정지"
                and s["stance"] == "정지 · 지지 확인" and s["active"] == "허가 없음"
                and s["command"] == "0.00 / 0.00 / 0.00")

    if not js("""return document.body.dataset.mode === 'SIM' && document.body.dataset.campus === 'true'
                 && byId('cloud-identity').textContent.startsWith('operator · ')
                 && byId('count').textContent === '0' && byId('session').textContent === '조종권 요청'
                 && !byId('session').disabled && byId('still').textContent === '안정 정지'"""):
        raise RuntimeError("Operator check needs an unused, stopped campus SIM")
    click("session")
    until(lambda s: s["session"] == "조종권 반납")
    click("manual-tab")
    click("manual [data-command=pause]")
    main = call("/window")
    other = call("/window/new", {"type": "tab"})["handle"]
    result = {}
    for case in ("keyup", "tab_hidden", "reload"):
        wait_for(lambda: js("return !byId('enable').disabled && !byId('view').hidden"))
        click("enable")
        ready = until(lambda s: s["manual"] == "입력 대기" and not s["locked"] and s["frame"])
        key("keyDown")
        try:
            moving = until(lambda s: s["manual"] == "이동 중" and s["active"] == "허가 중"
                           and s["command"].startswith("0.45 / ") and s["stance"] == "보행 중"
                           and s["clock"] >= ready["clock"] + .8 and s["frame"] > ready["frame"]
                           and s["speed"] and s["speed"] > 0, 3)
            if case == "tab_hidden":
                call("/window", {"handle": other})
                time.sleep(.3)
                call("/window", {"handle": main})
            elif case == "reload":
                call("/refresh", {})
                login()
                click("manual-tab")
            if case != "keyup":
                # Keep W down through the loss of focus / new connection.
                until(settled)
        finally:
            key("keyUp")
        stopped = until(settled)
        expected = "조종권 요청" if case == "reload" else "조종권 반납"

        def locked(s):
            if not settled(s) or s["session"] != expected:
                raise RuntimeError(f"New W accepted or stop lost without explicit preparation: {s}")
            return s["clock"] >= stopped["clock"] + .5

        key("keyDown")
        try:
            denied = until(locked)
        finally:
            key("keyUp")
        result[case] = dict(moving=moving, stopped=stopped, locked_until=denied["clock"])
    return result


def check(args):
    url = urlsplit(args.origin)
    if not url.port or args.origin != f"https://127.0.0.1:{url.port}":
        raise ValueError("Expected an exact loopback HTTPS origin with a port")
    # Accept the temporary browser certificate only after checking the exact
    # endpoint against the local demo CA. Never pass credentials on the CLI.
    tls = ssl.create_default_context(cafile=args.credentials / "tls.pem")
    conn = HTTPSConnection("127.0.0.1", url.port, context=tls, timeout=3)
    try:
        conn.request("GET", "/")
        if conn.getresponse().status != 200:
            raise RuntimeError("SIM console unavailable")
    finally:
        conn.close()
    with browser(args.firefox, args.driver) as call:
        def js(source):
            return call("/execute/sync", {"script": "const byId = id => document.getElementById(id); " + source,
                                         "args": []})

        def element(name):
            ref = call("/element", {"using": "css selector", "value": "#" + name})
            return "/element/" + next(iter(ref.values()))

        role = "operator" if args.operator else "observer"

        def login():
            wait_for(lambda: js("return !!byId('cloud-login')"))
            if call("/url") != args.origin + "/":
                raise RuntimeError("Unexpected redirect")
            call(element("username") + "/value", {"text": role})
            call(element("password") + "/value", {"text": (args.credentials / role).read_text().strip()})
            call(element("connect-cloud") + "/click", {})
            wait_for(lambda: js("return byId('link').textContent === '클라우드 연결' && "
                                "byId('physics-axes').textContent.includes('12/12축')"))

        call("/window/rect", {"width": 1440, "height": 960})
        call("/url", {"url": args.origin + "/"})
        login()
        clock = js("return byId('nav-clock').textContent")
        wait_for(lambda: js("return byId('nav-clock').textContent") != clock)
        result = js("""
            const visible = id => byId(id).getClientRects().length > 0;
            return {mode: document.body.dataset.mode, role: byId('cloud-identity').textContent,
                    map: byId('mapname').textContent, version: byId('version').textContent,
                    routes: Array.from(byId('library').querySelectorAll('.item > b'), el => el.textContent),
                    battery: byId('battery').textContent,
                    axes: byId('physics-axes').textContent, clock: byId('nav-clock').textContent,
                    live: byId('link').textContent === '클라우드 연결' && visible('map') && visible('nav-status'),
                    observer_only: ['session','stop','manual-tab','view','scenario','revoke-control']
                                      .every(id => !visible(id)), archive_visible: visible('open-clips')};
        """)
        if (result["mode"] != "SIM" or not result["role"].startswith(role + " · ")
                or "pair360_map" not in result["version"] or "v3" not in result["map"]
                or not result["live"] or not result["archive_visible"] or (not args.operator and not result["observer_only"])):
            raise RuntimeError("Unexpected browser UI " + str(result))
        if args.operator:
            result["keyboard"] = check_operator(call, js, element, login)
        call(element("disconnect-cloud") + "/click", {})
        wait_for(lambda: js("return !document.body.classList.contains('cloud-online')"))
        return dict(result, first_clock=clock, passed=True)


if __name__ == "__main__":
    ff = Path("/snap/firefox/current/usr/lib/firefox")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--origin", required=True)
    parser.add_argument("--credentials", type=Path, required=True)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--operator", action="store_true", help="Exercise W, key release, tab switch and reload in an idle SIM")
    parser.add_argument("--firefox", type=Path, default=ff / "firefox")
    parser.add_argument("--driver", type=Path, default=ff / "geckodriver")
    args = parser.parse_args()
    report = json.dumps(check(args), ensure_ascii=False, indent=2)
    if args.output:
        args.output.write_text(report + "\n", encoding="utf-8")
    print(report)
