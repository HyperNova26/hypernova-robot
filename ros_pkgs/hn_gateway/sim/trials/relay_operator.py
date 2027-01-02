#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Run the existing 12-axis operator scripts exclusively over a local TLS relay."""
import argparse
import asyncio
import base64
from contextlib import ExitStack
import json
from pathlib import Path
import socket
import ssl
import subprocess
import sys
import tempfile
import time

import aiohttp

from trials.patrol_http_trial import PatrolOperator
from trials.recovery_http_trial import RecoveryOperator
from hn_patrol.report_worker import report_target

CLOUD = Path(__file__).resolve().parents[4] / "runtime/cloud"
sys.path.insert(0, str(CLOUD))
from common import validate_clip
from report_pages import MAX_REPORT, PAGE_BYTES
from demo import credentials


def stop(child):
    if child.poll() is None:
        child.terminate()
        try:
            child.wait(timeout=4)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()


class RelayTrial:
    """One isolated account store and boot. Never persist credentials or grant IDs."""

    def __init__(self, stack, port):
        self.stack = stack
        root = self.root = Path(stack.enter_context(tempfile.TemporaryDirectory(prefix="hn-wss-")))
        tls, cert, device, _ = credentials(root)
        self.ctx = ssl.create_default_context(cafile=cert)
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            endpoint = f"127.0.0.1:{sock.getsockname()[1]}"
        self.origin, self.base = "https://" + endpoint, "wss://" + endpoint + "/v1/"
        # Exercise the same deployment entry point without accepting any external endpoint.
        config = root / "local.toml"
        config.write_text(f"""version = 1
mode = "SIM"
network = "loopback"
origin = "{self.origin}"
[relay]
bind = "127.0.0.1"
port = {endpoint.split(":")[1]}
cert_file = "{cert.name}"
key_file = "{tls.name}"
device_key_file = "{device.name}"
data_dir = "server"
[robot]
sim_port = {port}
ca_file = "{cert.name}"
device_key_file = "{device.name}"
data_dir = "robot"
""")
        self.relay_args = ("deploy.py", "--config", config, "relay")
        self.robot_args = ("deploy.py", "--config", config, "robot")
        self.runner = stack.enter_context(asyncio.Runner())
        self.metrics = dict(transport="WSS", mode="SIM", profile="loopback", calls={},
                            tx_bytes=0, rx_bytes=0, max_rpc_ms=0)
        self.runner.run(self.start())

    def launch(self, *argv):
        child = subprocess.Popen([sys.executable, "-B", CLOUD / argv[0], *argv[1:]])
        self.stack.callback(stop, child)
        return child

    async def start(self):
        self.http = aiohttp.ClientSession(connector=aiohttp.TCPConnector(ssl=self.ctx))
        self.stack.callback(lambda: self.runner.run(self.http.close()))
        await self.start_server()
        self.robot = self.launch(*self.robot_args)
        await self.connect()

    async def start_server(self):
        self.relay = self.launch(*self.relay_args)
        async with asyncio.timeout(10):
            while self.relay.poll() is None:
                try:
                    async with self.http.get(self.origin) as page:
                        assert page.status == 200 and "/cloud.js" in await page.text()
                        return
                except aiohttp.ClientConnectorError:
                    await asyncio.sleep(.05)
            raise RuntimeError("local relay exited")

    async def login(self, role):
        ws = await self.http.ws_connect(self.base + "operator", origin=self.origin, max_msg_size=8*1024**2)
        await ws.send_json(dict(type="login", username=role, password=(self.root / role).read_text()))
        reply = await ws.receive_json(timeout=4)
        if reply.get("type") == "ready" and reply["online"]:
            assert reply["mode"] == "SIM" and reply["role"] == reply["username"] == role
            return ws, {"Authorization": "Bearer " + reply["media_token"]}
        await ws.close()
        return None

    async def connect(self):
        async with asyncio.timeout(18):
            while self.robot.poll() is None:
                connected = await self.login("operator")
                if connected:
                    self.ws, self.media = connected
                    self.seq = 0
                    return
                await asyncio.sleep(.12)
            raise RuntimeError("local SIM adapter exited")

    async def rpc(self, op, token, body, expect, ws=None):
        self.seq += 1
        ws = self.ws if ws is None else ws
        data = json.dumps(dict(type="rpc", id=self.seq, op=op, token=token, body=body),
                          separators=(",", ":"), allow_nan=False)
        begin = time.monotonic()
        await ws.send_str(data)
        raw = await ws.receive_str(timeout=5)
        m = self.metrics
        m["max_rpc_ms"] = max(m["max_rpc_ms"], (time.monotonic()-begin)*1000)
        m["tx_bytes"] += len(data.encode())
        m["rx_bytes"] += len(raw.encode())
        m["calls"][op] = m["calls"].get(op, 0)+1
        reply = json.loads(raw)
        assert reply["type"] == "reply" and reply["id"] == self.seq
        status = reply.get("status", 200)
        assert status in expect, (op, status, reply.get("error"))
        result = reply["result" if status == 200 else "error"]
        if op == "report" and status == 200 and "report_part" in result:
            raw = bytearray()
            snapshot, size = result["snapshot"], result["size"]
            assert type(size) is int and PAGE_BYTES < size <= MAX_REPORT
            while True:
                assert (result["run_id"] == body and result["snapshot"] == snapshot
                        and result["offset"] == len(raw) and result["size"] == size)
                chunk = base64.b64decode(result["report_part"], validate=True)
                assert len(chunk) == min(PAGE_BYTES, size-len(raw))
                raw.extend(chunk)
                if len(raw) == size:
                    break
                cursor = dict(snapshot=snapshot, offset=len(raw), run_id=body)
                result = await self.rpc("report_part", token, cursor, (200,), ws)
            result = json.loads(raw)
        if op == "report" and status == 200:
            run, step = report_target(body)
            assert result["run"]["id"] == run
            if step is not None:
                assert result["step"] == step
                frame = result["frame"]
                assert frame is None or (frame["run_id"] == run and frame["step"] == step)
        return result

    async def clip(self, report, store, folder):
        event, = (e for e in report["events"] if e["kind"] == "INCIDENT")
        url = self.origin + "/v1/clips"
        async with asyncio.timeout(12):
            while True:
                async with self.http.get(url, headers=self.media) as response:
                    assert response.status == 200
                    clips = (await response.json())["clips"]
                matches = [c for c in clips if c["store_id"] == store and c["event_id"] == event["id"]]
                if matches:
                    break
                await asyncio.sleep(.2)
        meta, = matches
        assert meta["source"] == "SIM" and meta["run_id"] == report["run"]["id"]
        assert meta["kind"] == "INCIDENT" and meta["before_ms"] > 0 and meta["after_ms"] > 0
        async with self.http.get(url + "/" + meta["id"], headers=self.media) as response:
            assert response.status == 200 and response.content_type == "video/webm"
            binary = await response.read()
        validate_clip(meta, binary)
        path = folder / "incident.webm"
        with path.open("xb") as f:
            f.write(binary)
        frames = subprocess.check_output(["ffprobe", "-v", "error", "-select_streams", "v:0",
                                         "-count_frames", "-show_entries", "stream=nb_read_frames",
                                         "-of", "csv=p=0", path], timeout=10)
        assert int(frames) == meta["frames"]
        return meta


class Remote:
    def api(self, path, body=None, *, token=None, expect=(200,)):
        if path.startswith("report/"):
            path, body = "report", path.split("/", 1)[1]
        elif path.startswith("events?after="):
            path, body = "events", int(path.split("=")[1])
        remote = self.remote
        value = remote.runner.run(remote.rpc(path, self.token if token is None else token, body, expect))
        if path == "state":
            assert value["mode"] == "SIM" and value["nav2"]["physics"]["simulation_only"]
            assert remote.metrics.setdefault("store_id", value["store_id"]) == value["store_id"]
        return value


class RemotePatrol(Remote, PatrolOperator):
    pass


class RemoteRecovery(Remote, RecoveryOperator):
    pass


def execute(args):
    with ExitStack() as stack:
        op = (RemotePatrol if args.case == "patrol" else RemoteRecovery)(args.url)
        remote = op.remote = RelayTrial(stack, op.port)
        start = time.monotonic()
        metrics = remote.metrics
        metrics.update(case=args.case, passed=False)
        try:
            fault = args.fault
            if fault:
                from trials.relay_faults import interrupt
                interrupt(op, args.map, fault, metrics)
            else:
                op.run(args.map, args.case)
            metrics["runs"] = [r["run"]["id"] for r in op.result["reports"]]
            if args.case == "patrol" and not fault:
                metrics["clip"] = remote.runner.run(remote.clip(op.result["reports"][0],
                                                              metrics["store_id"], args.output.parent))
            metrics["passed"] = op.result["passed"]
        finally:
            try:
                if op.token and not remote.ws.closed:
                    op.api("release", {}, expect=(200, 403))
                remote.runner.run(remote.ws.close())
            finally:
                metrics["elapsed_s"] = time.monotonic()-start
                for path, data in ((args.output, op.result), (args.output.with_name("remote.json"), metrics)):
                    with path.open("x") as f:
                        json.dump(data, f, ensure_ascii=False, allow_nan=False)
                print(json.dumps(metrics, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--fault", choices=("auto", "manual", "position"))
    cli.add_argument("--url", required=True)
    cli.add_argument("--map", type=Path, required=True)
    cli.add_argument("--case", choices=("patrol", "recover", "mismatch"), required=True)
    cli.add_argument("--output", type=Path, required=True)
    if not __debug__:
        cli.error("enable assertions")
    execute(cli.parse_args())
