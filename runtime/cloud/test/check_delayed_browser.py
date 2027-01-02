#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Exercise W release and STOP through delayed HTTPS/WSS. Local MOCK only."""
import argparse
import base64
import asyncio
from contextlib import suppress
from itertools import cycle
import json
from pathlib import Path
import socket
import ssl
import sys
import tempfile
import threading
import time

from aiohttp import ClientSession, web

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from check_sim_browser import browser, wait_for
from demo import credentials
from relay import build_app
from robot import Robot, connect


LOOPBACK = "127.0.0.1"
DELAYS_MS = (6, 12, 8, 10)
STRESS_MS = (35, 40, 36, 39)  # Four hops per round trip, mean 150 ms before serialization.
BITS_PER_SECOND = 3_000_000


async def pipe(reader, writer, stress):
    # Preserve byte order without charging a whole RTT for each TLS fragment.
    normal, slow = cycle(DELAYS_MS), cycle(STRESS_MS)
    queued = asyncio.Queue(16)
    clock = asyncio.get_running_loop().time

    async def deliver():
        while True:
            due, chunk = await queued.get()
            await asyncio.sleep(max(0., due - clock()))
            writer.write(chunk)
            await writer.drain()

    task = asyncio.create_task(deliver())
    due = clock()
    try:
        while chunk := await reader.read(65536):
            latency = next(slow if stress.is_set() else normal) / 1000
            due = max(due, clock() + latency)
            if stress.is_set():
                due += 8 * len(chunk) / BITS_PER_SECOND
            await queued.put((due, chunk))
            if task.done():
                break
    except ConnectionError:
        pass
    finally:
        task.cancel()
        await asyncio.gather(task, return_exceptions=True)
        writer.close()


async def viewer(host, tls, password, samples, stress, progress):
    while not samples or not samples[-1][3]:
        await asyncio.sleep(.02)
    async with ClientSession() as session, session.ws_connect(
            "wss://" + host + "/v1/operator", ssl=tls, origin="https://" + host) as ws:
        await ws.send_json(dict(type="login", username="observer", password=password))
        login = await ws.receive_json(timeout=3)
        if login.get("role") != "observer" or not login["online"]:
            raise RuntimeError("Observer login failed")
        op, body, offset = "report", "history", 0
        while True:
            seq = len(progress) + 1
            await ws.send_json(dict(type="rpc", id=seq, op=op, token="", body=body))
            reply = await ws.receive_json(timeout=4)
            page = reply["result"]
            if reply["id"] != seq or page["run_id"] != "history" or page["offset"] != offset:
                raise RuntimeError("Unexpected report page")
            offset += len(base64.b64decode(page["report_part"], validate=True))
            progress.append((time.monotonic(), offset))
            if offset == page["size"]:
                return
            while not stress.is_set():  # Keep the same open snapshot for the slowdown.
                await asyncio.sleep(.01)
            op, body = "report_part", dict(run_id="history", snapshot=page["snapshot"], offset=offset)


def keyboard(args, url, password, samples, stress, progress):
    with browser(args.firefox, args.driver) as call:
        def element(selector, action, payload=None):
            ref = call("/element", {"using": "css selector", "value": selector})
            call("/element/" + next(iter(ref.values())) + "/" + action, payload or {})

        def wait_ui(condition):
            wait_for(lambda: call("/execute/sync", {"script": "const el = s => document.querySelector(s); "
                                                      + "return " + condition, "args": []}))

        def key(action):
            call("/actions", {"actions": [{"type": "key", "id": "keyboard",
                                           "actions": [{"type": action, "value": "w"}]}]})

        call("/window/rect", {"width": 1440, "height": 960})
        call("/url", {"url": url + "/"})
        wait_ui("!!el('#cloud-login')")
        if call("/url") != url + "/":
            raise RuntimeError("Unexpected redirect")
        element("#username", "value", {"text": "operator"})
        element("#password", "value", {"text": password})
        element("#connect-cloud", "click")
        wait_ui("document.body.dataset.mode === 'MOCK' && el('#link').textContent === '클라우드 연결'")
        element("#session", "click")
        wait_ui("el('#session').textContent === '조종권 반납'")
        element("#manual-tab", "click")
        element("#manual [data-command=pause]", "click")
        wait_for(lambda: samples[-1][2] == "PAUSED")
        result = {}
        for case in ("keyup", "stop", "slow_link"):
            if case == "slow_link":
                element("#manual [data-command=pause]", "click")
                wait_for(lambda: samples[-1][2] == "PAUSED" and progress, 3)
            wait_ui("!el('#enable').disabled && el('#still').textContent === '안정 정지'")
            element("#enable", "click")
            wait_ui("!el('[data-alias=KeyW]').disabled")
            key("keyDown")
            try:
                wait_for(lambda: samples[-1][1] == (.45, 0., 0.), 3)
                start = len(samples)
                time.sleep(.45)
                if not samples[start:] or any(row[1] != (.45, 0., 0.) for row in samples[start:]):
                    raise RuntimeError(f"Could not sustain forward movement before {case}")
                sent = time.monotonic()
                if case == "slow_link":
                    # While W is still physically down, introduce a slow path
                    # and simultaneous report traffic. Watch local expiry.
                    stress.set()
                    wait_for(lambda: not any(samples[-1][1]), 2)
                    wait_for(lambda: len(progress) >= 3, 3)
                if case != "keyup":
                    element("#stop", "click")  # Keep W down until well after the stop.
                    wait_for(lambda: samples[-1][2] == "STOP", 2)
                else:
                    key("keyUp")
                wait_for(lambda: not any(samples[-1][1]), 2)
                first = next(i for i in range(start, len(samples)) if not any(samples[i][1]))
                elapsed = 1000 * (samples[first][0] - sent)
                wait_for(lambda: samples[-1][0] - samples[first][0] > .6, 2)
                if not 0 <= elapsed <= 300 or any(any(row[1]) for row in samples[first:]):
                    raise RuntimeError(f"{case}: late stop or unintended movement ({elapsed:.1f} ms)")
                if not all(row[3] for row in samples[start:]):
                    raise RuntimeError(f"{case}: lost ownership")
                result[case] = dict(command_zero_ms=round(elapsed, 2), reason=samples[-1][2],
                                    motion_samples=first-start, zero_samples=len(samples)-first)
            finally:
                key("keyUp")
        before = len(progress)
        element("#session", "click")
        element("#modal button[value=ok]", "click")
        wait_for(lambda: not samples[-1][3] and len(progress) > before, 3)
        element("#disconnect-cloud", "click")
        wait_for(lambda: not samples[-1][3] and not any(samples[-1][1]), 3)
        return result


async def test(args, root):
    key, cert, device, operator = credentials(root)
    secret = device.read_text()
    robot = Robot(root / "mock")
    samples, progress = [], []
    stress = threading.Event()
    patrol = robot.gateway.patrol
    with patrol.transaction():
        patrol.write("INSERT INTO runs(id,name,status,provenance) VALUES('history','도서관','CANCELED','{}')")
        patrol.db.executemany("""INSERT INTO samples(run_id,at,attempt,x,y,yaw,speed,soc,control,command)
            VALUES('history',?,1,1.23,4.56,.11,.45,.55,'AUTO','[0.45,0,0]')""",
            ((i / 10,) for i in range(5306)))

    async def observe():
        # Observe the output at the simulator, independent of the delayed browser echo.
        gateway = robot.gateway
        while True:
            samples.append((time.monotonic(), gateway.sim.command, gateway.patrol.state["reason"],
                            bool(gateway.token)))
            await asyncio.sleep(.005)

    async def proxy(reader, writer):
        with suppress(ConnectionError):
            back, dest = await asyncio.open_connection(LOOPBACK, backend)
            await asyncio.gather(pipe(reader, dest, stress), pipe(back, writer, stress))
        writer.close()

    with socket.socket() as sock:
        sock.bind((LOOPBACK, 0))
        backend = sock.getsockname()[1]
        async with await asyncio.start_server(proxy, LOOPBACK, 0) as server:
            host = f"{LOOPBACK}:{server.sockets[0].getsockname()[1]}"
            url = "https://" + host
            tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            tls.load_cert_chain(cert, key)
            runner = web.AppRunner(build_app(url, secret, root / "server"), access_log=None, shutdown_timeout=2)
            await runner.setup()
            tasks = []
            try:
                await web.SockSite(runner, sock, ssl_context=tls).start()
                client = ssl.create_default_context(cafile=cert)
                tasks = [asyncio.create_task(job) for job in (
                    connect(robot, "wss://" + host + "/v1/robot", client, secret), robot.tick(), observe(),
                    viewer(host, client, (root / "observer").read_text(), samples, stress, progress))]
                outcomes = await asyncio.to_thread(keyboard, args, url, operator.read_text(), samples, stress, progress)
                return dict(mode=robot.mode, normal_ms_per_hop=DELAYS_MS, stressed_ms_per_hop=STRESS_MS,
                            stressed_bits_per_second=BITS_PER_SECOND, report_pages=len(progress), report_bytes=progress[-1][1],
                            **outcomes, released=True)
            finally:
                for task in tasks:
                    task.cancel()
                await asyncio.gather(*tasks, return_exceptions=True)
                await runner.cleanup()
                robot.close()


if __name__ == "__main__":
    ff = Path("/snap/firefox/current/usr/lib/firefox")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--firefox", type=Path, default=ff / "firefox")
    parser.add_argument("--driver", type=Path, default=ff / "geckodriver")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="hn-delayed-mock-") as directory:
        report = json.dumps(asyncio.run(test(args, Path(directory))), indent=2)
    if args.output:
        args.output.write_text(report + "\n", encoding="utf-8")
    print(report)
