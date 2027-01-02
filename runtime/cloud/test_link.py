# SPDX-License-Identifier: Apache-2.0
"""Two real WSS clients, a TLS relay and the MOCK patrol store, all on loopback."""
import asyncio
import base64
import hashlib
import json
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

from accounts import Accounts
from demo import credentials


HERE = Path(__file__).resolve().parent


class CloudFixture(unittest.IsolatedAsyncioTestCase):
    mode = "MOCK"
    robot_options = ()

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
        self.root = root = Path(tmp.name)
        tls, cert, device, operator = await asyncio.to_thread(credentials, root)
        self.key, self.device_key = operator.read_text(), device.read_text()
        self.db = Accounts(root / "server" / "accounts.sqlite3")
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = str(sock.getsockname()[1])
        self.origin = "https://127.0.0.1:" + port
        self.base = "wss://127.0.0.1:" + port + "/v1/"
        ctx = ssl.create_default_context(cafile=cert)
        self.http = aiohttp.ClientSession(connector=aiohttp.TCPConnector(ssl=ctx))
        self.addAsyncCleanup(self.http.close)
        self.relay_args = ("relay.py", "--mode", self.mode, "--origin", self.origin, "--port", port, "--cert", cert,
                           "--key", tls, "--device-key-file", device, "--data-dir", root / "server")
        await self.start_relay()
        self.robot_args = ("robot.py", "--url", self.base + "robot", "--ca", cert,
                                       "--device-key-file", device, "--data-dir", root / "data", *self.robot_options)
        self.robot = await self.launch(*self.robot_args)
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

    async def login(self, key, username="operator"):
        ws = await self.http.ws_connect(self.base + "operator", origin=self.origin)
        self.addAsyncCleanup(ws.close)
        await ws.send_json(dict(type="login", username=username, password=key))
        return ws, await ws.receive_json(timeout=3)

    async def connect(self):
        async with asyncio.timeout(10):
            while True:
                self.assertIsNone(self.robot.returncode, "robot exited before WSS login")
                self.ws, reply = await self.login(self.key)
                if reply["type"] == "ready" and reply["online"]:
                    self.media = {"Authorization": "Bearer " + reply["media_token"]}
                    self.assertEqual(reply["mode"], self.mode)
                    self.seq = 0
                    return
                self.assertEqual(reply.get("online"), False, reply)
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

    async def reader(self, role):
        ws, login = await self.login((self.root / role).read_text(), role)
        self.assertEqual(login["role"], role)
        self.assertTrue(login["online"])
        seq = 0

        async def rpc(op, body=None, status=200, token=""):
            nonlocal seq
            seq += 1
            await ws.send_json(dict(type="rpc", id=seq, op=op, token=token, body=body))
            reply = await ws.receive_json(timeout=3)
            self.assertEqual(reply["id"], seq)
            self.assertEqual(reply.get("status", 200), status, reply)
            return reply.get("result")

        return ws, rpc


class QueueContract(unittest.TestCase):
    def test_manual_prepare_cannot_use_the_key_release_or_stop_reservation(self):
        from accounts import Identity
        from relay import Link

        link = Link(object(), object(), Identity("operator", "operator", 1))

        def submit(op, body):
            return link.request(dict(type="rpc", id=link.last_id + 1, op=op, token="", body=body))

        for _ in range(16):
            submit("state", None)
        for body in (dict(pressed=False, prepare=True), dict(pressed=True), dict(pressed=0)):
            with self.subTest(body=body), self.assertRaises(asyncio.QueueFull):
                submit("teleop", body)
        for _ in range(4):
            self.assertEqual(submit("teleop", dict(pressed=False))["op"], "teleop")
        with self.assertRaises(asyncio.QueueFull):
            submit("teleop", dict(pressed=False))
        self.assertEqual(submit("command", dict(action="stop"))["op"], "command")
        self.assertEqual(submit("release", {})["op"], "release")


class CloudLink(CloudFixture):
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
        _, response = await self.login(self.key)
        self.assertFalse(response["online"])

    async def test_repeated_rpc_id_and_robot_loss_drop_operator(self):
        await self.claim()
        await self.ws.send_json(dict(type="rpc", id=self.seq, op="state", token=self.token, body=None))
        self.assertIn((await self.ws.receive(timeout=3)).type, (aiohttp.WSMsgType.CLOSE, aiohttp.WSMsgType.CLOSED))
        await self.connect()
        self.assertFalse((await self.rpc("state"))["session"]["mine"])
        self.robot.kill()
        await self.robot.wait()
        self.assertIn((await self.ws.receive(timeout=3)).type, (aiohttp.WSMsgType.CLOSE, aiohttp.WSMsgType.CLOSED))

    async def test_stop_with_full_rpc_window_and_delayed_replies(self):
        from robot import Robot

        # Keep the TLS relay and login flow. Drive the MOCK adapter ourselves
        # so we can withhold real replies without delaying the test by a lease.
        await self.shutdown(self.robot)
        await self.ws.receive(timeout=3)
        mock = Robot(self.root / "pressure")
        self.addCleanup(mock.close)
        mock.gateway.clock = lambda: 10.
        auth = {"Authorization": "Bearer " + self.device_key}
        async with self.http.ws_connect(self.base + "robot", headers=auth) as device:
            await device.send_json(dict(type="ready", mode="MOCK"))
            client, login = await self.login(self.key)
            self.assertTrue(login["online"])
            mock.receive(await device.receive_json(timeout=3))
            token, seq = "", 0

            async def send(op, body=None, *, reject=False):
                nonlocal seq
                seq += 1
                await client.send_json(dict(type="rpc", id=seq, op=op, token=token, body=body))
                if reject:
                    reply = await client.receive_json(timeout=3)
                    self.assertEqual((reply["id"], reply["status"]), (seq, 503))
                    return
                frame = await device.receive_json(timeout=3)
                self.assertEqual(frame["id"], seq)
                return mock.receive(frame)

            async def deliver(reply):
                await device.send_json(reply)
                received = await client.receive_json(timeout=3)
                self.assertEqual(received["id"], reply["id"])
                return received

            token = (await deliver(await send("claim", {})))["result"]["token"]
            mock.gateway.tick(.05)
            ticket = (await deliver(await send("state")))["result"]["session"]["ticket"]
            await deliver(await send("teleop", dict(pressed=False, ticket=ticket, seq=1)))
            press = dict(pressed=True, ticket=ticket, vx=.45, vy=0., wz=0.)
            await deliver(await send("teleop", dict(press, seq=2)))
            mock.gateway.tick(.05)
            self.assertGreater(mock.gateway.sim.speed, 0)

            held = [await send("state") for _ in range(16)]
            await send("teleop", dict(pressed=False, prepare=True, seq=3), reject=True)
            stop = await deliver(await send("command", dict(action="stop", request_id="m45-stop")))
            self.assertTrue(stop["result"]["ok"])
            self.assertEqual(mock.gateway.patrol.state["reason"], "STOP")
            self.assertFalse(mock.gateway.motion)
            for i in range(4):
                held.append(await send("teleop", dict(pressed=False, ticket=ticket, seq=3+i)))
            await send("teleop", dict(pressed=False, seq=7), reject=True)
            for reply in reversed(held):
                self.assertIn("result", await deliver(reply))
            self.assertEqual((await deliver(await send("teleop", dict(press, seq=8))))["status"], 400)
            mock.gateway.tick(.05)
            self.assertEqual(mock.gateway.sim.speed, 0)
            self.assertIn("result", await deliver(await send("release", {})))

    async def test_roles_revoke_only_the_observed_grant(self):
        observer, view = await self.reader("observer")
        _, supervise = await self.reader("supervisor")
        state = await self.claim()
        self.assertEqual(state["session"]["owner"], "operator")
        self.assertNotIn("grant", state["session"])
        self.assertIsNone((await view("state"))["session"]["ticket"])
        await view("state", token=self.token, status=403)
        for operation in ("claim", "command", "teleop", "inject", "heartbeat", "release", "revoke"):
            await view(operation, {}, status=403)
        await supervise("claim", {}, status=403)
        await self.rpc("revoke", {"grant": "fake"}, status=403)
        await observer.close()
        self.assertTrue((await self.rpc("state"))["session"]["mine"])
        old = (await supervise("state"))["session"]["grant"]
        await self.rpc("release", {})
        await self.arm_patrol()
        new = (await supervise("state"))["session"]["grant"]
        self.assertNotEqual(old, new)
        await supervise("revoke", {"grant": old}, status=400)
        self.assertTrue((await self.rpc("state"))["session"]["mine"])
        self.assertEqual(await supervise("revoke", {"grant": new}), {"revoked": True})
        self.assertIn((await self.ws.receive(timeout=3)).type, (aiohttp.WSMsgType.CLOSE, aiohttp.WSMsgType.CLOSED))
        held = await supervise("state")
        self.assertIsNone(held["session"]["owner"])
        self.assertEqual(held["queue_state"], "HELD")
        self.assertTrue(any(x["actor"] == "supervisor" and x["action"] == "revoked"
                            for x in self.db.history()))

    async def test_account_change_drops_idle_controller_and_media_access(self):
        _, view = await self.reader("observer")
        await self.arm_patrol()
        self.db.set_enabled("operator", False)
        url = self.origin + "/v1/clips"
        async with self.http.get(url, headers=self.media) as response:
            self.assertEqual(response.status, 403)
        self.assertIn((await self.ws.receive(timeout=2)).type, (aiohttp.WSMsgType.CLOSE, aiohttp.WSMsgType.CLOSED))
        self.assertEqual((await view("state"))["queue_state"], "HELD")
        _, denied = await self.login(self.key)
        self.assertEqual(denied["type"], "error")
        self.db.set_enabled("operator", True)
        self.db.set_role("operator", "observer")
        ws, login = await self.login(self.key)
        self.assertEqual(login["role"], "observer")
        await ws.send_json(dict(type="rpc", id=1, op="claim", body={}, token=""))
        self.assertEqual((await ws.receive_json(timeout=2))["status"], 403)
        async with self.http.get(url, headers=self.media) as response:
            self.assertEqual(response.status, 403)

    async def test_clip_spooled_across_outage_and_reboot(self):
        url = self.origin + "/v1/clips"
        # Like the browser, keep receiving state/WS pings while the pre-roll fills.
        start = (await self.rpc("state"))["now"]
        async with asyncio.timeout(12):
            while (await self.rpc("state"))["now"] < start + 5.2:
                await asyncio.sleep(.3)
        state = await self.claim()
        await self.rpc("inject", dict(action="estop", request_id="video-estop", ticket=state["session"]["ticket"]))
        event = next(e for e in await self.rpc("events", 0) if e["kind"] == "MOCK_ESTOP_LATCHED")
        self.relay.kill()
        await self.relay.wait()
        await self.ws.close()
        outbox = self.root / "data/clip-outbox"
        async with asyncio.timeout(15):
            while not list(outbox.glob("*.json")):
                await asyncio.sleep(.2)
        marker = next(outbox.glob("*.json"))
        saved = json.loads(marker.read_text())
        self.assertEqual((saved["event_id"], saved["store_id"]), (event["id"], state["store_id"]))
        self.assertEqual((saved["before_ms"], saved["after_ms"], saved["complete"]), (5000, 5000, True))
        await self.shutdown(self.robot)
        await self.start_relay()
        self.robot = await self.launch(*self.robot_args)
        await self.connect()
        async with asyncio.timeout(8):
            while marker.exists():
                await asyncio.sleep(.1)
        async with self.http.get(url, headers=self.media) as response:
            self.assertEqual((await response.json())["clips"], [saved])
        endpoint = url + "/" + saved["id"]
        device = {"Authorization": "Bearer " + self.device_key}
        for headers in ({}, device):
            async with self.http.get(endpoint, headers=headers) as response:
                self.assertEqual(response.status, 403)
        async with self.http.get(endpoint, headers=self.media) as response:
            self.assertEqual(response.content_type, "video/webm")
            binary = await response.read()
            self.assertEqual(hashlib.sha256(binary).hexdigest(), saved["sha256"])
        for auth, data, meta, status in [(self.media, binary, saved, 403), (device, binary, saved, 200),
                                         (device, binary[:-1], saved, 400),
                                         (device, binary, dict(saved, event_id=saved["event_id"] + 10), 409)]:
            headers = {**auth, "Content-Type": "video/webm", "X-HN-Clip": json.dumps(meta)}
            async with self.http.put(endpoint, data=data, headers=headers) as response:
                self.assertEqual(response.status, status)
        await self.shutdown(self.robot)
        await self.ws.close()
        await self.shutdown(self.relay)
        await self.start_relay()
        _, viewer = await self.login((self.root / "observer").read_text(), "observer")
        self.assertFalse(viewer["online"])
        headers = {"Authorization": "Bearer " + viewer["media_token"]}
        async with self.http.get(endpoint, headers=headers) as response:
            self.assertEqual(await response.read(), binary)
        async with self.http.get(url, headers=headers) as response:
            self.assertEqual((await response.json())["clips"], [saved])


if __name__ == "__main__":
    unittest.main(verbosity=2)
