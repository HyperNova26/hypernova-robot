#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Outbound WSS adapter for a MOCK or a locally attached integrated SIM."""
import argparse
import asyncio
import base64
import json
from pathlib import Path
import secrets
import ssl
import sys

import aiohttp
from yarl import URL

HERE = Path(__file__).resolve().parent
PACKAGES = HERE.parents[1] / "ros_pkgs"
sys.path[:0] = [str(HERE), str(PACKAGES / "hn_gateway"), str(PACKAGES / "hn_patrol")]
from common import ALLOWED, read_key
from recorder import Recorder, SimRecorder
from sim_client import SimGatewayClient
from hn_gateway.gateway import Gateway
from hn_patrol.engine import Patrol
from hn_patrol.route import CampusMap
from hn_patrol.sim import Simulator


class Robot:
    def __init__(self, data_dir: Path, *, sim_port=None):
        data_dir.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.clients = {}
        self.operator = self.grant = None
        self.mode = "SIM" if sim_port is not None else "MOCK"
        if self.mode == "SIM":
            self.gateway = sim = SimGatewayClient(sim_port)
            self.map = sim.map
            self.recorder = SimRecorder(data_dir, sim.grid, sim.png, sim.initial)
            return
        db = data_dir / "cloud-mock.sqlite3"
        seed = not db.exists()
        campus = CampusMap.synthetic()
        self.map = {"grid": dict(campus.metadata(), synthetic=True, mode="MOCK"),
                    "png": base64.b64encode(campus.png()).decode("ascii")}
        patrol = Patrol(db, campus, mode="MOCK")
        try:
            sim = Simulator(patrol)
            if seed:
                sim.seed_demo()
            self.gateway = Gateway(patrol, sim)
            self.gateway.tick(0.)
            self.recorder = Recorder(data_dir, self.gateway)
        except Exception:
            patrol.close()
            raise

    def disconnect(self, session=None):
        if session is None:
            self.clients.clear()
        else:
            self.clients.pop(session, None)
        if session is None or session == self.operator:
            self.operator = self.grant = None
            if self.gateway.token:
                # The expiry check in handle() can itself withdraw the lease.
                try:
                    self.gateway.handle("release", self.gateway.token, {})
                    if self.mode == "MOCK":
                        self.recorder.sample()
                except PermissionError:
                    if self.gateway.token:
                        raise

    def close(self):
        try:
            self.disconnect()
        finally:
            self.recorder.close()
            if self.mode == "MOCK":
                self.gateway.patrol.close()

    def receive(self, message):
        """The authenticated relay binds a role and account once, on open."""
        if not isinstance(message, dict):
            raise ValueError("invalid envelope")
        kind, session = message.get("type"), message.get("session")
        if not isinstance(session, str) or not session:
            raise ValueError("invalid session")
        if kind == "open":
            role, name = message.get("role"), message.get("username")
            if (role not in ALLOWED or not isinstance(name, str) or not 1 <= len(name) <= 32
                    or session in self.clients or (role == "operator" and self.operator)):
                raise ValueError("invalid client")
            self.clients[session] = (role, name, 0)
            if role == "operator":
                self.operator = session
            return
        if session not in self.clients:
            return
        if kind == "close":
            self.disconnect(session)
            return
        serial = message.get("id")
        if kind != "rpc" or type(serial) is not int or serial < 1:
            raise ValueError("invalid RPC")
        reply = {"type": "reply", "session": session, "id": serial}
        role, name, last = self.clients[session]
        if serial <= last:
            return dict(reply, status=400, error="이미 처리한 요청입니다.")
        self.clients[session] = (role, name, serial)
        try:
            op, token, body = message["op"], message["token"], message["body"]
            if op not in ALLOWED[role] or (role != "operator" and token):
                raise PermissionError("요청 권한이 없습니다.")
            if (not isinstance(token, str) or (op in ("map", "state") and body is not None)
                    or (op == "events" and type(body) is not int)
                    or (op == "report" and not isinstance(body, str))):
                raise ValueError("요청 형식 오류")
            json.dumps(body, allow_nan=False, ensure_ascii=False).encode()
            if op == "revoke":
                if not self.gateway.token or not self.grant or body != {"grant": self.grant}:
                    raise ValueError("조종권이 변경되었습니다. 다시 확인하세요.")
                self.gateway.handle("release", self.gateway.token, {})
                if self.mode == "MOCK":
                    self.recorder.sample()
                revoked = self.operator
                self.disconnect(revoked)
                return dict(reply, result={"revoked": True}, revoked_session=revoked)
            if op == "claim":
                body = {"operator": name}  # Never trust the browser's display name.
            result = self.map if op == "map" else self.gateway.handle(op, token, body)
            if self.mode == "MOCK" and op in ("command", "inject", "release"):
                # An event between two ticks belongs to the current MOCK timestamp.
                self.recorder.sample()
            if op == "claim":
                self.grant = secrets.token_urlsafe(18)
            if op == "state":
                result["store_id"] = self.recorder.store_id
                if self.mode == "SIM" and role != "operator":
                    # Leave the camera health indicator and archive available,
                    # but do not transmit a live exposure on a read-only link.
                    result["camera"] = None
                if role == "supervisor":
                    result["session"]["grant"] = self.grant if self.gateway.token else None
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
            if self.mode == "SIM":
                # The SIM alone drives its own clock and lease. Anonymous
                # snapshots cannot create operator tickets or renew control.
                deadline = loop.time() + .1
                self.recorder.sample(await asyncio.to_thread(self.gateway.observe))
            else:
                deadline = loop.time() + self.gateway.period
                self.gateway.tick(self.gateway.period)
                self.recorder.sample()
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
                        await ws.send_json({"type": "ready", "mode": robot.mode})
                        print(f"HYPER {robot.mode} · relay connected", flush=True)
                        delay = 1
                        async for frame in ws:
                            if frame.type != aiohttp.WSMsgType.TEXT:
                                break
                            message = json.loads(frame.data)
                            reply = (await asyncio.to_thread(robot.receive, message)
                                     if robot.mode == "SIM" else robot.receive(message))
                            if reply is not None:
                                await asyncio.wait_for(ws.send_json(reply), timeout=1.)
                            await asyncio.sleep(0)  # A burst of buffered frames must yield to tick.
                    finally:
                        robot.disconnect()  # Before waiting for the WebSocket close handshake.
            except (aiohttp.ClientError, OSError, asyncio.TimeoutError, ValueError, RecursionError) as exc:
                print(f"Relay unavailable ({type(exc).__name__})", file=sys.stderr, flush=True)
            await asyncio.sleep(delay)
            delay = min(15, delay * 2)


async def upload(recorder, url, tls, key):
    """A separate HTTPS channel never occupies the control socket or synthesizes heartbeats."""
    base = url.with_scheme("https").with_path("/v1/clips/")
    headers = {"Authorization": "Bearer " + key, "Content-Type": "video/webm"}
    async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=30)) as client:
        delay = 1
        while True:
            try:
                pending = await asyncio.to_thread(recorder.pending)
                rejected = False
                for meta, path in pending:
                    data = await asyncio.to_thread(path.read_bytes)
                    info = {**headers, "X-HN-Clip": json.dumps(meta, allow_nan=False)}
                    async with client.put(base / meta["id"], data=data, ssl=tls,
                                          allow_redirects=False, headers=info) as response:
                        if response.status in (400, 409):
                            print(f"Clip {meta['id']} retained (HTTP {response.status})", file=sys.stderr)
                            rejected = True
                            continue  # A rejected record must not starve later events.
                        if response.status != 200:
                            raise ValueError(f"HTTP {response.status}")
                        ack = await response.json()
                        if ack != {"id": meta["id"], "sha256": meta["sha256"]}:
                            raise ValueError("Clip acknowledgement mismatch")
                    await asyncio.to_thread(recorder.ack, meta["id"])
                delay = min(15, delay * 2) if rejected else 1
                await asyncio.sleep(delay if rejected else .5)
            except (aiohttp.ClientError, OSError, TimeoutError, ValueError) as exc:
                print(f"Clip retained for retry ({type(exc).__name__})", file=sys.stderr, flush=True)
                await asyncio.sleep(delay)
                delay = min(15, delay * 2)


async def run(url, tls, key, data_dir, sim_port=None):
    robot = Robot(data_dir, sim_port=sim_port)
    try:
        async with asyncio.TaskGroup() as tasks:
            tasks.create_task(robot.tick())
            tasks.create_task(connect(robot, url, tls, key))
            tasks.create_task(upload(robot.recorder, url, tls, key))
    finally:
        robot.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", type=URL, required=True, help="wss://host:port/v1/robot")
    parser.add_argument("--ca", type=Path, help="Private CA in PEM format (default: system CAs)")
    parser.add_argument("--device-key-file", type=Path, required=True)
    parser.add_argument("--data-dir", type=Path, required=True)
    parser.add_argument("--sim-port", type=int, help="Use the existing M36/M42 HTTP server at 127.0.0.1:PORT")
    args = parser.parse_args()
    url = args.url
    if args.sim_port is not None and (url.host != "127.0.0.1" or not 1024 <= args.sim_port <= 65535):
        parser.error("Integrated SIM requires loopback WSS and an unprivileged local SIM port")
    if (url.scheme != "wss" or not url.host or url.user is not None or url.password is not None
            or url.raw_path != "/v1/robot" or url.query_string or url.fragment):
        parser.error("expected wss://host:port/v1/robot without credentials, query or fragment")
    try:
        asyncio.run(run(url, ssl.create_default_context(cafile=args.ca), read_key(args.device_key_file),
                        args.data_dir, args.sim_port))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
