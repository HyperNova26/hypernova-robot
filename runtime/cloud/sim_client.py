# SPDX-License-Identifier: Apache-2.0
"""Outbound client for one local M36/M42 HTTP Gateway. No ROS or motion code."""
import base64
from http.client import HTTPConnection, HTTPException
import json
import re
import secrets
from threading import Lock
import time

from hn_gateway.gateway import validate
from report_pages import MAX_REPORT


class SimIdentityError(ConnectionError):
    """A changed SIM must be checked again at startup, never silently adopted."""


class SimGatewayClient:
    """Keep the localhost grant private and forward the original tickets unchanged."""

    def __init__(self, port):
        if type(port) is not int or not 1024 <= port <= 65535:
            raise ValueError("Expected an unprivileged SIM port")
        self.port = port
        self._grant_lock = Lock()
        self.token = self._local = self.stream = None
        self.grid = grid = self._request("map")
        if (grid.get("mode") != "SIM" or grid.get("synthetic") is not False
                or grid.get("sim_nogo") is not True or grid.get("frame") != "pair360_map"
                or not grid.get("version")):
            raise ValueError("Expected SIM campus map and no-go layer")
        self.png = self._request("map.png")
        self.map = dict(grid=grid, png=base64.b64encode(self.png).decode("ascii"))
        deadline = time.monotonic() + 10
        while True:
            self.initial = self.observe()
            self.stream = self.initial["event_stream"]
            if self.initial["nav2"]["physics"].get("feedback_axes") == 12:
                break
            if time.monotonic() >= deadline:
                raise ValueError("Expected 12-axis SIM feedback")
            time.sleep(.1)

    def _request(self, path, token="", body=None, *, report=False):
        # No redirects, proxies or user-selected hosts. No transport retries
        # after a timeout, even when the response may have been lost.
        connection = HTTPConnection("127.0.0.1", self.port, timeout=4. if report else 1.)
        try:
            headers = {"Origin": f"http://127.0.0.1:{self.port}", "Content-Type": "application/json",
                       "X-HN-Session": token}
            url = "/map.png" if path == "map.png" else "/api/" + path
            data = None if body is None else json.dumps(body, allow_nan=False)
            connection.request("GET" if data is None else "POST", url, data, headers)
            response = connection.getresponse()
            if report and response.status == 200:
                if response.getheader("X-HN-Event-Stream") != self.stream:
                    raise SimIdentityError("SIM changed during report read")
                # Only loopback report data uses the bounded snapshot buffer.
                # Never parse a multi-megabyte body on the WSS event loop.
                size = int(response.getheader("Content-Length", "-1"))
                if not 0 < size <= MAX_REPORT:
                    raise ValueError("보고서 크기 한도를 초과했습니다.")
                raw = response.read(size)
                if len(raw) != size:
                    raise ConnectionError("Incomplete report")
                return raw
            raw = response.read(4 * 1024**2 + 1)
            if response.status in (408, 429) or response.status >= 500:
                raise ConnectionError("SIM Gateway unavailable")
            if len(raw) > 4 * 1024**2 or response.status not in (200, 400, 403):
                raise SimIdentityError("Unexpected SIM Gateway response")
            if path == "map.png" and response.status == 200 and raw.startswith(b"\x89PNG\r\n\x1a\n"):
                return raw
            result = json.loads(raw)
            if response.status == 403:
                raise PermissionError(result["error"])
            if response.status == 400:
                raise ValueError(result["error"])
            return result
        except HTTPException as exc:
            raise ConnectionError("SIM Gateway disconnected") from exc
        finally:
            connection.close()

    def report_snapshot(self, run_id):
        if not isinstance(run_id, str) or not re.fullmatch(r"[a-zA-Z0-9_-]{1,128}", run_id):
            raise ValueError("NO_RUN")
        return self._request("report/" + run_id, report=True)

    def observe(self, token=""):
        state = self._request("state", token)
        nav = state.get("nav2") or {}
        physics = nav.get("physics") or {}
        if (state.get("mode") != "SIM" or state.get("map_version") != self.grid["version"]
                or nav.get("system_sim") is not True or nav.get("drawn_routes") is not True
                or physics.get("simulation_only") is not True or "camera" not in state
                or not state.get("event_stream") or self.stream and state["event_stream"] != self.stream):
            raise SimIdentityError("Integrated campus SIM changed or unavailable")
        return state

    def _forget(self, grant):
        # An old HTTP response must never clear a replacement grant.
        with self._grant_lock:
            if self.token == grant:
                self.token = self._local = None

    def handle(self, op, token, body):
        # No blocking I/O under this lock. Pin both halves of the grant before
        # a concurrent withdrawal or a late response can change either one.
        with self._grant_lock:
            grant, local = self.token, self._local
        owns = bool(grant and token.isascii() and secrets.compare_digest(token, grant))
        if op == "state":
            state = self.observe(local if owns else "")
            if not state["session"]["owner"] or (owns and not state["session"]["mine"]):
                self._forget(grant)
            return state
        if op == "events" and 0 <= body < 2**63:
            return self._request(f"events?after={body}")
        if op == "report":
            return json.loads(self.report_snapshot(body))
        if not isinstance(body, dict) or op not in ("claim", "release", "heartbeat", "command", "teleop"):
            raise ValueError("SIM_CONTROL_UNAVAILABLE")
        if op == "claim":
            # Recheck the same map and boot before requesting a new grant.
            self.observe()
            local = self._request("claim", body=body)["token"]
            with self._grant_lock:
                self._local, self.token = local, secrets.token_urlsafe(32)
                return {"token": self.token}
        if not owns:
            raise PermissionError("조종권이 없습니다.")
        if op == "command":
            action, params = body.get("action"), body.get("params", {})
            if not isinstance(action, str) or not isinstance(params, dict):
                raise ValueError("요청 형식 오류")
            validate(action, params)
        try:
            return self._request(op, local, body)
        except PermissionError:
            self._forget(grant)
            raise
        finally:
            if op == "release":
                self._forget(grant)
