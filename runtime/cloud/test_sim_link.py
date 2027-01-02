# SPDX-License-Identifier: Apache-2.0
"""Real HTTPS/WSS and Gateway HTTP endpoints with a stationary SIM feedback double.

Physics and ROS are exercised by the independent campus trial, not this contract fixture.
"""
import asyncio
import base64
import hashlib
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time
import unittest
from unittest.mock import patch

from test_link import CloudFixture

PKGS = Path(__file__).resolve().parents[2] / "ros_pkgs"
sys.path[:0] = [str(PKGS / "hn_gateway"), str(PKGS / "hn_patrol")]
from hn_gateway.gateway import Gateway
from hn_gateway.server import Server
from hn_patrol.engine import Observation, Patrol
from hn_patrol.route import CampusMap
from sim_client import SimGatewayClient, SimIdentityError


class Stationary(Gateway):
    mode = "SIM"
    pixels = bytes((177, 31, 21)) * (160 * 78)

    def _connection(self, connected):
        self.patrol.tick(Observation(*self.patrol.map.station, connected=connected))

    def _zero(self):
        self.motion = 0

    def tick(self, dt):
        self._expire(self.clock())
        self._connection(bool(self.token))

    def snapshot(self):
        state = self.patrol.snapshot()
        step = int(time.monotonic() * 25)
        state.update(robot=vars(self.patrol.obs), nav2=dict(system_sim=True, drawn_routes=True,
                     physics=dict(simulation_only=True, feedback_axes=12)),
                     camera=dict(step=step, fresh=True, age_ms=0, lifetime_ms=250, width=160, height=78,
                                 rgb=base64.b64encode(self.pixels).decode(), sha256=hashlib.sha256(self.pixels).hexdigest()))
        return state


def stationary_gateway(self, db=":memory:"):
    campus = CampusMap.synthetic()
    patrol = Patrol(db, campus, mode="SIM", web_nav2=True)
    self.addCleanup(patrol.close)
    grid = dict(campus.metadata(), sim_nogo=True)  # Contract only, no campus assets.
    campus.metadata = lambda: grid
    self.local = Stationary(patrol, None)
    self.gateway_server = server = Server(self.local, campus, 0, synthetic=False)
    stop = threading.Event()
    worker = threading.Thread(target=server.run, args=(stop,), daemon=True)
    worker.start()
    self.addCleanup(worker.join, 3)
    self.addCleanup(stop.set)
    return server.server_port


class SimLink(CloudFixture):
    mode = "SIM"

    async def asyncSetUp(self):
        port = stationary_gateway(self)
        self.robot_options = ("--sim-port", str(port))
        await super().asyncSetUp()

    async def submit(self, op, body=None):
        self.seq += 1
        await self.ws.send_json(dict(type="rpc", id=self.seq, op=op, token=self.token, body=body))
        return self.seq

    async def test_stop_overtakes_blocked_http_and_fences_queued_and_inflight_motion(self):
        state = await self.claim()
        ticket = state["session"]["ticket"]
        params = dict(run_id=state["run_id"], expected_queue_version=state["queue_version"])
        read, write, resume = threading.Event(), threading.Event(), threading.Event()
        original, attempts = self.gateway_server.call, []

        def gate(op, token, body):
            if op == "state" and token:
                result = original(op, token, body)
                read.set()
                resume.wait(2)
                return result
            if op == "command" and body.get("action") == "arm":
                attempts.append(body["request_id"])
                write.set()
                resume.wait(2)
            return original(op, token, body)

        with patch.object(self.gateway_server, "call", gate):
            try:
                snapshot = await self.submit("state")
                self.assertTrue(await asyncio.to_thread(read.wait, .8))
                arm = dict(action="arm", params=params, ticket=ticket)
                flying = await self.submit("command", dict(arm, request_id="arm-inflight"))
                self.assertTrue(await asyncio.to_thread(write.wait, .8))
                queued = await self.submit("command", dict(arm, request_id="arm-queued"))
                stop = await self.submit("command", dict(action="stop", request_id="stop-now"))
                answers = [await self.ws.receive_json(timeout=.8) for _ in range(2)]
                by_id = {item["id"]: item for item in answers}
                self.assertIn("result", by_id[stop])
                self.assertEqual(by_id[queued]["status"], 409)
                self.assertEqual(self.local.patrol.state["queue_state"], "HELD")
            finally:
                resume.set()
            answers = [await self.ws.receive_json(timeout=2) for _ in range(2)]
            by_id = {item["id"]: item for item in answers}
            self.assertIn("result", by_id[snapshot])
            self.assertEqual(by_id[flying]["status"], 400)
            self.assertEqual(attempts, ["arm-inflight"])
            self.assertEqual((await self.rpc("state"))["queue_state"], "HELD")

    async def test_old_state_cannot_erase_new_grant_after_release(self):
        await self.claim()
        read, resume = threading.Event(), threading.Event()
        old_token, original = self.local.token, self.gateway_server.call

        def gate(op, token, body):
            if op == "state" and token == old_token:
                read.set()
                resume.wait(2)
            return original(op, token, body)

        with patch.object(self.gateway_server, "call", gate):
            try:
                old = await self.submit("state")
                self.assertTrue(await asyncio.to_thread(read.wait, .8))
                await self.rpc("release", {})
                self.assertTrue((await self.claim())["session"]["mine"])
                self.assertNotEqual(self.local.token, old_token)
            finally:
                resume.set()
            late = await self.ws.receive_json(timeout=2)
            self.assertEqual(late["id"], old)
            self.assertFalse(late["result"]["session"]["mine"])
            self.assertTrue((await self.rpc("state"))["session"]["mine"])

    async def test_key_up_skips_queued_press_but_preserves_heartbeat_order(self):
        ticket = (await self.claim())["session"]["ticket"]
        blocked, resume = threading.Event(), threading.Event()
        original, received = self.gateway_server.call, []

        def gate(op, token, body):
            if op in ("heartbeat", "teleop"):
                received.append((op, body["seq"]))
                if op == "heartbeat" and body["seq"] == 1:
                    blocked.set()
                    resume.wait(2)
            return original(op, token, body)

        with patch.object(self.gateway_server, "call", gate):
            try:
                first = await self.submit("heartbeat", dict(ticket=ticket, seq=1))
                self.assertTrue(await asyncio.to_thread(blocked.wait, .8))
                press = await self.submit("teleop", dict(ticket=ticket, seq=1, pressed=True))
                second = await self.submit("heartbeat", dict(ticket=ticket, seq=2))
                release = await self.submit("teleop", dict(ticket=ticket, seq=2, pressed=False))
                replies = [await self.ws.receive_json(timeout=.8) for _ in range(2)]
                by_id = {item["id"]: item for item in replies}
                self.assertEqual(by_id[press]["status"], 409)
                # Stationary has no teleop controller. It must still get the
                # withdrawal first and report the real local decision.
                self.assertEqual(by_id[release]["error"], "SIM_CONTROL_UNAVAILABLE")
            finally:
                resume.set()
            replies = [await self.ws.receive_json(timeout=2) for _ in range(2)]
            self.assertEqual([r["id"] for r in replies if "result" in r], [first, second])
            self.assertEqual(received, [("heartbeat", 1), ("teleop", 2), ("heartbeat", 2)])

    async def test_anonymous_recording_503_keeps_wss_and_grant(self):
        await self.claim()
        failed, recovered = threading.Event(), threading.Event()
        original = self.gateway_server.call

        def transient(op, token, body):
            if op == "state" and not token:
                if not failed.is_set():
                    failed.set()
                    raise TimeoutError  # Request maps this to HTTP 503.
                recovered.set()
            return original(op, token, body)

        with patch.object(self.gateway_server, "call", transient):
            self.assertTrue(await asyncio.to_thread(failed.wait, .6))
            self.assertTrue(await asyncio.to_thread(recovered.wait, .6))
            self.assertTrue((await self.rpc("state"))["session"]["mine"])
            self.assertIsNone(self.robot.returncode)

    async def test_web_grant_is_distinct_and_revocable(self):
        grid = (await self.rpc("map"))["grid"]
        self.assertEqual((grid["mode"], grid["sim_nogo"]), ("SIM", True))
        _, observer = await self.reader("observer")
        _, supervisor = await self.reader("supervisor")
        state = await self.claim()
        self.assertEqual(state["nav2"]["physics"]["feedback_axes"], 12)
        self.assertEqual(state["session"]["owner"], "operator")
        self.assertNotEqual(self.local.token, self.token)
        self.assertIn("rgb", state["camera"])
        observed = await observer("state")
        self.assertIsNone(observed["session"]["ticket"])
        self.assertIsNone(observed["camera"])
        await observer("command", {}, status=403)
        await self.rpc("inject", dict(action="clear"), status=400)
        await self.rpc("command", dict(action="record_charge", request_id="local-only"), status=400)
        ticket = state["session"]["ticket"]
        await self.rpc("heartbeat", dict(ticket=ticket, seq=1))
        reviewed = await supervisor("state")
        self.assertIsNone(reviewed["camera"])
        grant = reviewed["session"]["grant"]
        await supervisor("revoke", dict(grant=grant))
        self.assertIsNone(self.local.token)
        await self.ws.close()
        await self.connect()
        await self.rpc("release", {}, status=403)
        await self.claim()
        await self.rpc("heartbeat", dict(ticket=ticket, seq=1), status=400)
        await supervisor("revoke", dict(grant=grant), status=400)
        self.assertTrue((await self.rpc("state"))["session"]["mine"])
        self.relay.kill()
        await self.relay.wait()
        async with asyncio.timeout(1.3):
            while self.local.token:
                await asyncio.sleep(.025)

    @unittest.skipUnless(shutil.which("ffmpeg"), "ffmpeg required for the SIM video test")
    async def test_clip_uses_observed_rgb_and_survives_link_loss(self):
        await asyncio.sleep(.55)
        await self.claim()
        await self.rpc("command", dict(action="stop", request_id="sim-stop"))
        event = next(e for e in await self.rpc("events", 0) if e["kind"] == "HELD")
        await self.ws.close()
        self.relay.kill()
        await self.relay.wait()
        async with asyncio.timeout(12):
            while not list((self.root / "data/sim-clip-outbox").glob("*.json")):
                await asyncio.sleep(.1)
        await self.start_relay()
        await self.connect()
        url = self.origin + "/v1/clips"
        async with asyncio.timeout(12):
            while True:
                async with self.http.get(url, headers=self.media) as response:
                    clips = (await response.json())["clips"]
                if clips:
                    break
                await asyncio.sleep(.1)
        clip, = clips
        self.assertEqual((clip["event_id"], clip["source"]), (event["id"], "SIM"))
        self.assertFalse(clip["complete"])
        self.assertGreater(clip["before_ms"], 0)
        self.assertGreaterEqual(clip["after_ms"], 4600)
        async with self.http.get(url + "/" + clip["id"], headers=self.media) as response:
            binary = await response.read()
        self.assertEqual(hashlib.sha256(binary).hexdigest(), clip["sha256"])
        rgb = await asyncio.to_thread(subprocess.check_output, [
            "ffmpeg", "-nostdin", "-loglevel", "error", "-i", "pipe:0",
            "-vf", "crop=2:2:128:80", "-frames:v", "1", "-pix_fmt", "rgb24", "-f", "rawvideo", "-"],
            input=binary, timeout=5)
        self.assertTrue(all(abs(a-b) < 12 for a, b in zip(rgb[:3], Stationary.pixels[:3], strict=True)))


class Identity(unittest.TestCase):
    def test_bad_commands_never_reach_http_and_stop_keeps_original_body(self):
        client = SimGatewayClient.__new__(SimGatewayClient)
        client._grant_lock = threading.Lock()
        client.token, client._local = "web-token", "local-token"
        with patch.object(client, "_request", return_value={}) as request:
            for body in (dict(action=[]), dict(action="stop", params=[]), dict(action="clear"),
                         dict(action="ack", params={"event_id": 1, "operator": "other"}),
                         dict(action="arm", params={"run_id": None})):
                with self.subTest(body=body), self.assertRaises(ValueError):
                    client.handle("command", "web-token", body)
            request.assert_not_called()
            stop = dict(action="stop", request_id="stop-once")
            client.handle("command", "web-token", stop)
            request.assert_called_once_with("command", "local-token", stop)

    def test_replacement_stream_is_not_a_temporary_camera_outage(self):
        client = SimGatewayClient.__new__(SimGatewayClient)
        client.stream, client.grid = "original", {"version": "v3"}
        state = dict(mode="SIM", map_version="v3", event_stream="replacement", camera=None,
                     nav2=dict(system_sim=True, drawn_routes=True, physics=dict(simulation_only=True)))
        with patch.object(client, "_request", return_value=state):
            with self.assertRaises(SimIdentityError):
                client.observe()

    def test_wrong_map_or_real_mode_refused_before_any_claim(self):
        grid = dict(mode="SIM", synthetic=False, sim_nogo=True, frame="pair360_map", version="v3")
        for change in (dict(mode="REAL"), dict(mode="MOCK"), dict(synthetic=True), dict(sim_nogo=False)):
            with patch.object(SimGatewayClient, "_request", return_value=dict(grid, **change)) as request:
                with self.assertRaises(ValueError):
                    SimGatewayClient(18080)
                request.assert_called_once_with("map")


if __name__ == "__main__":
    unittest.main(verbosity=2)
