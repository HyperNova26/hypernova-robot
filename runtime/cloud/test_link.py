# SPDX-License-Identifier: Apache-2.0
"""Two real WSS clients, a TLS relay and the MOCK patrol store, all on loopback."""
import asyncio
import base64
from pathlib import Path
import socket
import ssl
import sys
import tempfile
import unittest

try:
    import aiohttp
except ModuleNotFoundError:
    if __name__ == "__main__":
        raise
    raise unittest.SkipTest("Install runtime/cloud/requirements.txt for the WSS integration suite")

from demo import credentials


HERE = Path(__file__).resolve().parent


class CloudLink(unittest.IsolatedAsyncioTestCase):
    async def launch(self, script, *args):
        child = await asyncio.create_subprocess_exec(sys.executable, "-B", HERE / script, *args)
        self.addAsyncCleanup(self.shutdown, child)
        return child

    @staticmethod
    async def shutdown(child):
        if child.returncode is None:
            child.terminate()
            try:
                await asyncio.wait_for(child.wait(), 3)
            except TimeoutError:
                child.kill()
                await child.wait()

    async def asyncSetUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="hn-wss-")
        self.addCleanup(tmp.cleanup)
        root = Path(tmp.name)
        tls, cert, device, operator = await asyncio.to_thread(credentials, root)
        self.key, self.device_key = operator.read_text(), device.read_text()
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = str(sock.getsockname()[1])
        self.origin = "https://127.0.0.1:" + port
        self.base = "wss://127.0.0.1:" + port + "/v1/"
        ctx = ssl.create_default_context(cafile=cert)
        self.http = aiohttp.ClientSession(connector=aiohttp.TCPConnector(ssl=ctx))
        self.addAsyncCleanup(self.http.close)
        self.relay_args = ("relay.py", "--origin", self.origin, "--port", port, "--cert", cert,
                           "--key", tls, "--device-key-file", device, "--operator-key-file", operator)
        await self.start_relay()
        self.robot = await self.launch("robot.py", "--url", self.base + "robot", "--ca", cert,
                                       "--device-key-file", device, "--data-dir", root / "data")
        self.token = ""
        await self.connect()

    async def start_relay(self):
        self.relay = await self.launch(*self.relay_args)
        async with asyncio.timeout(10):
            while True:
                self.assertIsNone(self.relay.returncode, "relay exited before serving HTTPS")
                try:
                    async with self.http.get(self.origin) as page:
                        self.assertEqual(page.status, 200)
                        self.assertIn('/cloud.js', await page.text())
                    break
                except aiohttp.ClientConnectorError:
                    await asyncio.sleep(.05)

    async def login(self, key):
        ws = await self.http.ws_connect(self.base + "operator", origin=self.origin)
        self.addAsyncCleanup(ws.close)
        await ws.send_json(dict(type="login", key=key))
        return ws, await ws.receive_json(timeout=3)

    async def connect(self):
        async with asyncio.timeout(10):
            while True:
                self.assertIsNone(self.robot.returncode, "robot exited before WSS login")
                self.ws, reply = await self.login(self.key)
                if reply["type"] == "ready":
                    self.assertEqual(reply["mode"], "MOCK")
                    self.seq = 0
                    return
                self.assertEqual(reply["type"], "error")
                await self.ws.close()
                await asyncio.sleep(.1)

    async def rpc(self, op, body=None, *, status=200):
        self.seq += 1
        await self.ws.send_json(dict(type="rpc", id=self.seq, op=op, token=self.token, body=body))
        reply = await self.ws.receive_json(timeout=3)
        self.assertEqual((reply["type"], reply["id"]), ("reply", self.seq))
        self.assertEqual(reply.get("status", 200), status, reply.get("error"))
        return reply["result" if status == 200 else "error"]

    async def claim(self):
        self.token = (await self.rpc("claim", {"operator": "관제 노트북"}))["token"]
        return await self.rpc("state")

    async def test_separate_credentials_origin_and_single_operator(self):
        for route, kwargs, status in [
            ("operator", {"origin": "https://other.invalid"}, 403),
            ("operator", {}, 403),
            ("robot", {"headers": {"Authorization": "Bearer " + self.key}}, 403),
            ("robot", {"headers": {"Authorization": "Bearer " + self.device_key}}, 409),
        ]:
            with self.assertRaises(aiohttp.WSServerHandshakeError) as denial:
                async with self.http.ws_connect(self.base + route, **kwargs):
                    self.fail("unexpected upgrade")
            self.assertEqual(denial.exception.status, status)
        other, denial = await self.login(self.key)
        self.assertEqual(denial["type"], "error")
        await other.close()
        campus = await self.rpc("map")
        self.assertTrue(campus["grid"]["synthetic"])
        self.assertTrue(base64.b64decode(campus["png"]).startswith(b"\x89PNG\r\n\x1a\n"))
        await self.ws.close()
        _, denial = await self.login(self.device_key)
        self.assertEqual(denial["type"], "error")

    async def test_no_synthetic_heartbeat_or_stale_movement(self):
        state = await self.claim()
        ticket = state["session"]["ticket"]
        await self.rpc("heartbeat", dict(ticket=ticket, seq=1))
        await self.rpc("teleop", dict(ticket=ticket, seq=1, pressed=False))
        press = dict(ticket=ticket, pressed=True, keys="KeyW", vx=.45, vy=0., wz=0.)
        await self.rpc("teleop", dict(press, seq=2))
        self.assertTrue((await self.rpc("state"))["session"]["manual"])
        await asyncio.sleep(.3)
        state = await self.rpc("state")
        self.assertFalse(state["session"]["manual"])
        self.assertEqual(state["robot"]["vx"], 0)
        await self.rpc("teleop", dict(ticket=state["session"]["ticket"], seq=3, pressed=False))
        await self.rpc("teleop", dict(press, seq=4), status=400)
        # Status polling keeps the socket live but must never extend the 1.5 s lease.
        for _ in range(5):
            await asyncio.sleep(.3)
            state = await self.rpc("state")
        self.assertIsNone(state["session"]["owner"])
        await self.rpc("heartbeat", dict(ticket=ticket, seq=2), status=403)

    async def arm_patrol(self):
        state = await self.claim()
        for action, params in [("enqueue", {"route_id": 1}), ("arm", {"run_id": None})]:
            await self.rpc("command", dict(action=action, request_id="wss-test-" + action,
                                          ticket=state["session"]["ticket"],
                                          params=dict(params, expected_queue_version=state["queue_version"])))
            state = await self.rpc("state")
        self.assertEqual(state["queue_state"], "ARMED")

    async def test_disconnect_holds_queue_and_rejects_old_token(self):
        await self.arm_patrol()
        await self.ws.close()
        await self.connect()
        state = await self.rpc("state")
        self.assertIsNone(state["session"]["owner"])
        self.assertEqual(state["queue_state"], "HELD")
        await self.rpc("command", dict(action="stop", request_id="old-token"), status=403)
        self.assertEqual((await self.claim())["queue_state"], "HELD")

    async def test_relay_crash_does_not_restart_patrol(self):
        await self.arm_patrol()
        self.relay.kill()
        await self.relay.wait()
        await self.ws.close()
        await self.start_relay()
        await self.connect()
        state = await self.rpc("state")
        self.assertIsNone(state["session"]["owner"])
        self.assertEqual(state["queue_state"], "HELD")
        self.assertEqual((await self.claim())["queue_state"], "HELD")

    async def test_refuse_real_device_and_unlisted_operations(self):
        await self.ws.send_json(dict(type="rpc", id=1, op="raw", token="", body={}))
        self.assertIn((await self.ws.receive(timeout=3)).type, (aiohttp.WSMsgType.CLOSE, aiohttp.WSMsgType.CLOSED))
        await self.connect()
        await self.shutdown(self.robot)
        await self.ws.receive(timeout=3)
        auth = {"Authorization": "Bearer " + self.device_key}
        async with self.http.ws_connect(self.base + "robot", headers=auth) as ws:
            await ws.send_json(dict(type="ready", mode="REAL"))
            self.assertIn((await ws.receive(timeout=3)).type, (aiohttp.WSMsgType.CLOSE, aiohttp.WSMsgType.CLOSED))
        _, denial = await self.login(self.key)
        self.assertEqual(denial["type"], "error")

    async def test_repeated_rpc_id_and_robot_loss_drop_operator(self):
        await self.claim()
        await self.ws.send_json(dict(type="rpc", id=self.seq, op="state", token=self.token, body=None))
        self.assertIn((await self.ws.receive(timeout=3)).type, (aiohttp.WSMsgType.CLOSE, aiohttp.WSMsgType.CLOSED))
        await self.connect()
        self.assertFalse((await self.rpc("state"))["session"]["mine"])
        self.robot.kill()
        await self.robot.wait()
        self.assertIn((await self.ws.receive(timeout=3)).type, (aiohttp.WSMsgType.CLOSE, aiohttp.WSMsgType.CLOSED))


if __name__ == "__main__":
    unittest.main(verbosity=2)
