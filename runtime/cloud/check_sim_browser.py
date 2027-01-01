#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Optional read-only Firefox check for a temporary localhost SIM relay."""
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

        call("/window/rect", {"width": 1440, "height": 960})
        call("/url", {"url": args.origin + "/"})
        wait_for(lambda: js("return !!byId('cloud-login')"))
        if call("/url") != args.origin + "/":
            raise RuntimeError("Unexpected redirect")
        call(element("username") + "/value", {"text": "observer"})
        call(element("password") + "/value", {"text": (args.credentials / "observer").read_text().strip()})
        call(element("connect-cloud") + "/click", {})
        wait_for(lambda: js("return byId('link').textContent === '클라우드 연결' && "
                            "byId('physics-axes').textContent.includes('12/12축')"))
        clock = js("return byId('nav-clock').textContent")
        wait_for(lambda: js("return byId('nav-clock').textContent") != clock)
        result = js("""
            const visible = id => byId(id).getClientRects().length > 0;
            return {mode: document.body.dataset.mode, role: byId('cloud-identity').textContent,
                    map: byId('mapname').textContent, version: byId('version').textContent,
                    axes: byId('physics-axes').textContent, clock: byId('nav-clock').textContent,
                    live: byId('link').textContent === '클라우드 연결' && visible('map') && visible('nav-status'),
                    observer_only: ['session','stop','manual-tab','view','scenario','revoke-control']
                                      .every(id => !visible(id)), archive_visible: visible('open-clips')};
        """)
        if (result["mode"] != "SIM" or not result["role"].startswith("observer · ")
                or "pair360_map" not in result["version"] or "v3" not in result["map"]
                or not all(result[k] for k in ("live", "observer_only", "archive_visible"))):
            raise RuntimeError("Unexpected observer UI " + str(result))
        call(element("disconnect-cloud") + "/click", {})
        wait_for(lambda: js("return !document.body.classList.contains('cloud-online')"))
        return dict(result, first_clock=clock, passed=True)


if __name__ == "__main__":
    ff = Path("/snap/firefox/current/usr/lib/firefox")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--origin", required=True)
    parser.add_argument("--credentials", type=Path, required=True)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--firefox", type=Path, default=ff / "firefox")
    parser.add_argument("--driver", type=Path, default=ff / "geckodriver")
    args = parser.parse_args()
    report = json.dumps(check(args), ensure_ascii=False, indent=2)
    if args.output:
        args.output.write_text(report + "\n", encoding="utf-8")
    print(report)
