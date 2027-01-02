# SPDX-License-Identifier: Apache-2.0
"""Move one MOCK service from a direct TLS listener to a forwarded port on loopback."""
import asyncio
import hashlib
import json
from pathlib import Path
import socket
import ssl
import tempfile
import unittest

from cloud_support import CloudFixture, aiohttp, credentials


async def pipe(reader, writer):
    try:
        while data := await reader.read(65536):
            writer.write(data)
            await writer.drain()
    except ConnectionError:
        pass
    finally:
        writer.close()


class DeploymentLink(CloudFixture):
    async def asyncSetUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="hn-profile-")
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        _, cert, device, operator = await asyncio.to_thread(credentials, self.root)
        self.key, self.device_key, self.token = operator.read_text(), device.read_text(), ""
        tls = ssl.create_default_context(cafile=cert)
        self.http = aiohttp.ClientSession(connector=aiohttp.TCPConnector(ssl=tls))
        self.addAsyncCleanup(self.http.close)

    async def start_profile(self, name, *, forwarded):
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = public = sock.getsockname()[1]
            if forwarded:
                async def forward(reader, writer):
                    # TLS, WebSocket upgrade and Host pass unchanged through the edge.
                    try:
                        async with asyncio.timeout(10):
                            while True:
                                try:
                                    upstream, relay = await asyncio.open_connection("127.0.0.1", port)
                                    break
                                except ConnectionRefusedError:
                                    await asyncio.sleep(.05)
                        await asyncio.gather(pipe(reader, relay), pipe(upstream, writer))
                    finally:
                        writer.close()

                edge = await asyncio.start_server(forward, "127.0.0.1", 0)
                self.addAsyncCleanup(edge.wait_closed)
                self.addCleanup(edge.close)
                public = edge.sockets[0].getsockname()[1]
                self.assertNotEqual(public, port)

        self.origin = f"https://127.0.0.1:{public}"
        self.base = f"wss://127.0.0.1:{public}/v1/"
        profile = self.root / f"{name}.toml"
        profile.write_text(f"""version = 1
mode = "MOCK"
network = "published"
origin = "{self.origin}"
[relay]
bind = "127.0.0.1"
port = {port}
cert_file = "tls.pem"
key_file = "tls.key"
device_key_file = "device"
data_dir = "server"
[robot]
ca_file = "tls.pem"
device_key_file = "device"
data_dir = "robot"
""")
        args = ("deploy.py", "--config", profile)
        self.relay_args = (*args, "relay")
        await self.start_relay()
        self.robot = await self.launch(*args, "robot")
        await self.connect()
        async with self.http.get(self.origin) as page:
            self.assertIn(self.base.removesuffix("/v1/"), page.headers["Content-Security-Policy"])
        with self.assertRaises(aiohttp.WSServerHandshakeError) as denied:
            async with self.http.ws_connect(self.base + "operator", origin="https://wrong.invalid"):
                self.fail("unexpected WebSocket upgrade")
        self.assertEqual(denied.exception.status, 403)
        if forwarded:
            async with self.http.get(f"https://127.0.0.1:{port}") as wrong_host:
                self.assertEqual(wrong_host.status, 403)

    async def test_change_profile_keeps_data_and_retires_authority(self):
        await self.start_profile("direct", forwarded=False)
        first = await self.claim()
        self.assertTrue(first["session"]["mine"])
        await self.rpc("inject", dict(action="estop", request_id="profile-estop", ticket=first["session"]["ticket"]))
        event = next(e for e in await self.rpc("events", 0) if e["kind"] == "MOCK_ESTOP_LATCHED")
        await self.rpc("release", {})
        async with asyncio.timeout(15):
            while True:
                await self.rpc("state")  # Service WS pings while the real recorder encodes its post-roll.
                async with self.http.get(self.origin + "/v1/clips", headers=self.media) as response:
                    clips = (await response.json())["clips"]
                if clips:
                    break
                await asyncio.sleep(.2)
        clip, = clips
        self.assertEqual((clip["store_id"], clip["event_id"]), (first["store_id"], event["id"]))
        old_ticket = (await self.claim())["session"]["ticket"]
        old_media, old_token = self.media, self.token
        await self.shutdown(self.relay)
        await self.shutdown(self.robot)
        await self.ws.close()

        # Same accounts, trust root, archive and robot store. Only the profile changes.
        await self.start_profile("forwarded", forwarded=True)
        state = await self.rpc("state")
        self.assertEqual(state["store_id"], first["store_id"])
        self.assertNotEqual(state["event_stream"], first["event_stream"])
        self.assertIsNone(state["session"]["owner"])
        self.assertFalse(any(state["robot"]["command"]))
        await self.rpc("release", {}, status=403)
        self.assertTrue((await self.claim())["session"]["mine"])
        self.assertNotEqual(self.token, old_token)
        await self.rpc("heartbeat", dict(seq=1, ticket=old_ticket), status=400)
        await self.rpc("release", {})
        endpoint = self.origin + "/v1/clips/" + clip["id"]
        async with self.http.get(endpoint, headers=old_media) as denied:
            self.assertEqual(denied.status, 403)
        async with self.http.get(endpoint, headers=self.media) as response:
            video = await response.read()
            self.assertEqual(hashlib.sha256(video).hexdigest(), clip["sha256"])
        headers = {"Authorization": "Bearer " + self.device_key, "Content-Type": "video/webm",
                   "X-HN-Clip": json.dumps(clip)}
        async with self.http.put(endpoint, data=video, headers=headers) as response:
            self.assertEqual(await response.json(), dict(id=clip["id"], sha256=clip["sha256"]))
        async with self.http.get(self.origin + "/v1/clips", headers=self.media) as response:
            self.assertEqual((await response.json())["clips"], [clip])


if __name__ == "__main__":
    unittest.main(verbosity=2)
