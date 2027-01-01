#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Outbound WSS adapter for one local MOCK patrol. No ROS or hardware transport."""
import argparse
import asyncio
import base64
import json
from pathlib import Path
import ssl
import sys

import aiohttp
from yarl import URL

HERE = Path(__file__).resolve().parent
PACKAGES = HERE.parents[1] / "ros_pkgs"
sys.path[:0] = [str(HERE), str(PACKAGES / "hn_gateway"), str(PACKAGES / "hn_patrol")]
from common import OPERATIONS, read_key
from hn_gateway.gateway import Gateway
from hn_patrol.engine import Patrol
from hn_patrol.route import CampusMap
from hn_patrol.sim import Simulator


class Robot:
    def __init__(self, data_dir: Path):
        data_dir.mkdir(mode=0o700, parents=True, exist_ok=True)
        db = data_dir / "cloud-mock.sqlite3"
        seed = not db.exists()
        campus = CampusMap.synthetic()
        self.map = {"grid": dict(campus.metadata(), synthetic=True, mode="MOCK"),
                    "png": base64.b64encode(campus.png()).decode("ascii")}
        self.session = None
        self.last_id = 0
        patrol = Patrol(db, campus, mode="MOCK")
        try:
            sim = Simulator(patrol)
            if seed:
                sim.seed_demo()
            self.gateway = Gateway(patrol, sim)
            self.gateway.tick(0.)
        except Exception:
            patrol.close()
            raise

    def disconnect(self):
        self.session = None
        if self.gateway.token:
            # An expired lease can disappear in handle() before release runs.
            try:
                self.gateway.handle("release", self.gateway.token, {})
            except PermissionError:
                if self.gateway.token:
                    raise

    def close(self):
        try:
            self.disconnect()
        finally:
            self.gateway.patrol.close()

    def receive(self, message):
        """Handle frames in wire order. A new browser never inherits the previous lease."""
        if not isinstance(message, dict):
            raise ValueError("invalid envelope")
        kind, session = message.get("type"), message.get("session")
        if not isinstance(session, str) or not session:
            raise ValueError("invalid session")
        if kind == "open":
            self.disconnect()
            self.session, self.last_id = session, 0
            return
        if self.session != session:
            return
        if kind == "close":
            self.disconnect()
            return
        serial = message.get("id")
        if kind != "rpc" or type(serial) is not int or serial < 1:
            raise ValueError("invalid RPC")
        reply = {"type": "reply", "session": session, "id": serial}
        if serial <= self.last_id:
            return dict(reply, status=400, error="이미 처리한 요청입니다.")
        self.last_id = serial
        try:
            op, token, body = message["op"], message["token"], message["body"]
            if (op not in OPERATIONS or not isinstance(token, str)
                    or (op in ("map", "state") and body is not None)
                    or (op == "events" and type(body) is not int)
                    or (op == "report" and not isinstance(body, str))):
                raise ValueError("요청 형식 오류")
            # Prevent non-finite values and lone surrogates reaching the DB.
            json.dumps(body, allow_nan=False, ensure_ascii=False).encode()
            result = self.map if op == "map" else self.gateway.handle(op, token, body)
            return dict(reply, result=result)
        except PermissionError as exc:
            return dict(reply, status=403, error=str(exc))
        except (KeyError, TypeError, OverflowError, RecursionError, UnicodeError):
            return dict(reply, status=400, error="요청 형식 오류")
        except ValueError as exc:
            return dict(reply, status=400, error=str(exc))

    async def tick(self):
        # Separate from reads, writes and reconnect backoff. Never replay missed ticks.
        loop = asyncio.get_running_loop()
        while True:
            deadline = loop.time() + self.gateway.period
            self.gateway.tick(self.gateway.period)
            await asyncio.sleep(max(0., deadline - loop.time()))


async def reject_redirect(*_):
    raise aiohttp.ClientError("WSS redirect refused")


async def connect(robot, url, tls, key):
    trace = aiohttp.TraceConfig()
    trace.on_request_redirect.append(reject_redirect)
    headers = {"Authorization": "Bearer " + key}
    async with aiohttp.ClientSession(trace_configs=[trace], timeout=aiohttp.ClientTimeout(total=10)) as client:
        delay = 1
        while True:
            try:
                async with client.ws_connect(url, ssl=tls, headers=headers, heartbeat=5,
                                             autoclose=False, max_msg_size=256 * 1024) as ws:
                    try:
                        await ws.send_json({"type": "ready", "mode": "MOCK"})
                        print("HYPER MOCK · relay connected", flush=True)
                        delay = 1
                        async for frame in ws:
                            if frame.type != aiohttp.WSMsgType.TEXT:
                                break
                            reply = robot.receive(json.loads(frame.data))
                            if reply is not None:
                                await asyncio.wait_for(ws.send_json(reply), timeout=1.)
                            await asyncio.sleep(0)  # A burst of buffered frames must yield to tick.
                    finally:
                        robot.disconnect()  # Before waiting for the WebSocket close handshake.
            except (aiohttp.ClientError, OSError, asyncio.TimeoutError, ValueError, RecursionError) as exc:
                print(f"Relay unavailable ({type(exc).__name__})", file=sys.stderr, flush=True)
            await asyncio.sleep(delay)
            delay = min(15, delay * 2)


async def run(args):
    tls = ssl.create_default_context(cafile=args.ca)
    key = read_key(args.device_key_file)
    robot = Robot(args.data_dir)
    try:
        async with asyncio.TaskGroup() as tasks:
            tasks.create_task(robot.tick())
            tasks.create_task(connect(robot, args.url, tls, key))
    finally:
        robot.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", type=URL, required=True, help="wss://host:port/v1/robot")
    parser.add_argument("--ca", type=Path, help="Private CA in PEM format (default: system CAs)")
    parser.add_argument("--device-key-file", type=Path, required=True)
    parser.add_argument("--data-dir", type=Path, required=True)
    args = parser.parse_args()
    url = args.url
    if (url.scheme != "wss" or not url.host or url.user is not None or url.password is not None
            or url.raw_path != "/v1/robot" or url.query_string or url.fragment):
        parser.error("expected wss://host:port/v1/robot without credentials, query or fragment")
    try:
        asyncio.run(run(args))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
