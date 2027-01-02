# SPDX-License-Identifier: Apache-2.0
"""Use a private ephemeral IPv4 loopback server and the in-memory MOCK database."""
from http.client import HTTPConnection
import json
import threading
import unittest
from concurrent.futures import ThreadPoolExecutor

from hn_gateway.gateway import Gateway
from hn_gateway.server import Server
from hn_patrol.engine import Patrol
from hn_patrol.route import CampusMap
from hn_patrol.sim import Simulator


class LocalHTTPTest(unittest.TestCase):
    def setUp(self):
        campus = CampusMap.synthetic()
        self.patrol = Patrol(":memory:", campus)
        self.addCleanup(self.patrol.close)
        sim = Simulator(self.patrol)
        sim.seed_demo()
        self.server = Server(Gateway(self.patrol, sim), campus, 0, synthetic=True)
        self.stop = threading.Event()
        worker = threading.Thread(target=self.server.run, args=(self.stop,), daemon=True)
        worker.start()
        self.addCleanup(worker.join, 3)
        self.addCleanup(self.stop.set)
        self.origin = "http://127.0.0.1:" + str(self.server.server_port)

    def request(self, path, data=None, token="", origin=None, expect=200):
        client = HTTPConnection("127.0.0.1", self.server.server_port, timeout=3)
        try:
            headers = {"Origin": origin or self.origin, "X-HN-Session": token, "Content-Type": "application/json"}
            client.request("GET" if data is None else "POST", path, None if data is None else json.dumps(data), headers)
            response = client.getresponse()
            body = response.read()
            self.assertEqual(response.status, expect, body[:300])
            self.assertIn("frame-ancestors 'none'", response.getheader("Content-Security-Policy"))
            self.assertIn("img-src 'self' data:", response.getheader("Content-Security-Policy"))
            return json.loads(body) if response.getheader("Content-Type").startswith("application/json") else body
        finally:
            client.close()

    def test_assets_and_browser_contract(self):
        self.assertIn("순찰 관제", self.request("/").decode())
        for asset in ("/app.js", "/map.js", "/style.css"):
            self.assertTrue(self.request(asset))
        self.assertTrue(self.request("/map.png").startswith(b"\x89PNG"))
        self.assertTrue(self.request("/api/map")["synthetic"])
        self.request("/../setup.py", expect=400)
        self.request("/api/claim", {"operator": "peer"}, origin="http://example.invalid", expect=403)
        token = self.request("/api/claim", {"operator": "운영자"})["token"]
        self.request("/api/claim", {"operator": "다른 탭"}, expect=400)
        state = self.request("/api/state", token=token)
        self.assertEqual(state["mode"], "MOCK")
        self.assertTrue(state["session"]["mine"])
        self.assertIsNone(self.request("/api/state")["session"]["ticket"])
        ticket = state["session"]["ticket"]
        self.request("/api/heartbeat", {"seq": 1, "ticket": ticket}, token)
        command = dict(request_id="same-http-id", action="enqueue", ticket=ticket,
                       params={"route_id": 1, "expected_queue_version": state["queue_version"]})
        self.request("/api/command", command, expect=403)
        self.request("/api/command", dict(command, params={"route_id": 1}), token, expect=400)
        with ThreadPoolExecutor(2) as pool:
            a, b = pool.map(lambda _: self.request("/api/command", command, token), range(2))
        self.assertEqual(a, b)
        self.assertEqual(len(self.request("/api/state")["queue"]), 1)
        self.assertTrue(self.request("/api/events?after=0"))
        self.request("/api/command", dict(command, request_id="cmd-0002", action="drive"), token, expect=400)
        self.request("/api/release", {}, token)
        self.request("/api/heartbeat", {"seq": 2, "ticket": ticket}, token, expect=403)

    def test_waiting_stop_precedes_next_tick_even_after_http_timeout(self):
        token = self.request("/api/claim", {"operator": "운영자"})["token"]
        state = self.request("/api/state", token=token)
        ticket = state["session"]["ticket"]
        enqueue = dict(request_id="job-before-stall", action="enqueue", ticket=ticket,
                       params={"route_id": 1, "expected_queue_version": state["queue_version"]})
        self.request("/api/command", enqueue, token)
        state = self.request("/api/state", token=token)
        ticket = state["session"]["ticket"]
        original = self.server.gateway.handle
        entered, unblock = threading.Event(), threading.Event()

        def delayed(op, session, data):
            result = original(op, session, data)
            if op == "command" and data["action"] == "arm" and not entered.is_set():
                entered.set()
                unblock.wait(2)
            return result

        self.server.gateway.handle = delayed
        arm = dict(request_id="slow-arm-01", action="arm", ticket=ticket,
                   params={"run_id": None, "expected_queue_version": state["queue_version"]})
        stop = dict(request_id="stop-now-01", action="stop")
        self.server.response_timeout = .12
        try:
            self.request("/api/command", arm, token, expect=503)
            self.assertTrue(entered.is_set())
            # The client giving up must not cancel the enqueued safety action.
            self.request("/api/command", stop, token, expect=503)
        finally:
            self.server.response_timeout = 4.
            unblock.set()
        state = self.request("/api/state", token=token)
        self.assertEqual(state["queue_state"], "HELD")
        self.assertEqual(state["reason"], "STOP")
        self.assertEqual(state["runs"], [])
        # Lost response to arm: the same ID returns its result without rearming.
        self.assertTrue(self.request("/api/command", arm, token)["ok"])
        self.assertEqual(self.request("/api/state")["queue_state"], "HELD")
        self.request("/api/command", dict(arm, request_id="new-stale-arm"), token, expect=400)
        self.request("/api/command", dict(arm, action="pause"), token, expect=400)

    def test_simultaneous_controller_claim_has_a_single_winner(self):
        def claim(name):
            connection = HTTPConnection("127.0.0.1", self.server.server_port, timeout=3)
            try:
                connection.request("POST", "/api/claim", json.dumps({"operator": name}),
                                   {"Origin": self.origin, "Content-Type": "application/json"})
                reply = connection.getresponse()
                reply.read()
                return reply.status
            finally:
                connection.close()

        with ThreadPoolExecutor(2) as pool:
            self.assertEqual(sorted(pool.map(claim, ("A", "B"))), [200, 400])
