# SPDX-License-Identifier: Apache-2.0
"""Two real WSS clients, a TLS relay and the MOCK patrol store, all on loopback."""
import asyncio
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

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE))

from accounts import Accounts
from demo import credentials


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
