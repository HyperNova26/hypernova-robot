# SPDX-License-Identifier: Apache-2.0
"""Force each SIM tick to fill its period without relying on wall-clock sleeps."""
from concurrent.futures import Future, TimeoutError
from itertools import count
from queue import Full, PriorityQueue
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from hn_gateway import server
from hn_gateway.gateway import Gateway
from hn_patrol.engine import Patrol
from hn_patrol.route import CampusMap
from hn_patrol.sim import Simulator


@pytest.mark.parametrize("arrival", [("state",), ("heartbeat", "teleop"), ("teleop", "release", "stop")])
def test_pending_http_work_between_full_ticks(monkeypatch, arrival):
    now = 0.
    events = []
    stopped = server.threading.Event()
    app = server.Server.__new__(server.Server)
    app.pending = PriorityQueue()
    app.serve_forever = app.shutdown = app.server_close = Mock()
    monkeypatch.setattr(server, "time", SimpleNamespace(monotonic=lambda: now))

    def tick(period):
        nonlocal now
        events.append("tick")
        now += period
        if len(events) == 1:
            for i, op in enumerate(arrival):
                priority = {"stop": 0, "release": 1}.get(op, 2)
                app.pending.put((priority, i, Future(), op, "", {}))
        else:
            stopped.set()

    app.gateway = SimpleNamespace(period=.02, speed=1, tick=tick, handle=lambda op, *_: events.append(op))
    app.run(stopped)
    # Service one regular request without delaying another full tick. Pending
    # withdrawals still have priority, and a burst must not starve motion ticks.
    between = events[1:events.index("tick", 1)]
    assert between == (["stop", "release"] if "stop" in arrival else [arrival[0]])


def test_stop_during_acceleration_precedes_next_substep_and_parked_input():
    app = server.Server.__new__(server.Server)
    app.pending, app.serial, app.response_timeout = server._Inbox(), count(), 0.
    app.serve_forever = app.shutdown = app.server_close = Mock()
    stopped = server.threading.Event()
    events = []
    app.pending.put((2, next(app.serial), Future(), "teleop", "", {}))

    def tick(period):
        events.append("tick")
        if len(events) == 1:
            with pytest.raises(TimeoutError):
                app.call("command", "", {"action": "stop"})

    def handle(op, _, body):
        events.append(body.get("action", op))
        if op == "teleop":
            stopped.set()

    app.gateway = SimpleNamespace(period=.02, speed=2, tick=tick, handle=handle)
    app.run(stopped)
    assert events == ["tick", "stop", "tick", "teleop"]


def test_continuous_withdrawals_do_not_starve_safety_tick():
    app = server.Server.__new__(server.Server)
    app.pending, app.serial = server._Inbox(), count()
    app.serve_forever = app.shutdown = app.server_close = Mock()
    stopped = server.threading.Event()
    events = []

    def enqueue():
        app.pending.put((1, next(app.serial), Future(), "release", "", {}))

    def handle(op, *_):
        events.append(op)
        if len(events) < 100:
            enqueue()

    def tick(period):
        events.append("tick")
        stopped.set()

    enqueue()
    app.gateway = SimpleNamespace(period=.02, speed=1, tick=tick, handle=handle)
    app.run(stopped)
    assert events == ["release", "tick"]


def test_full_queue_admits_stop_and_rejects_delayed_movement():
    patrol = Patrol(":memory:", CampusMap.synthetic())
    try:
        app = server.Server.__new__(server.Server)
        app.pending, app.serial, app.response_timeout = server._Inbox(), count(), 0.
        sim = Simulator(patrol)
        sim.seed_demo()
        gateway = app.gateway = Gateway(patrol, sim, clock=lambda: 10.)
        token = gateway.handle("claim", body={"operator": "m45"})["token"]
        gateway.tick(.05)
        ticket = gateway.handle("state", token)["session"]["ticket"]
        gateway.handle("teleop", token, dict(pressed=False, ticket=ticket, seq=1))
        press = dict(pressed=True, ticket=ticket, vx=.45, vy=0., wz=0.)
        gateway.handle("teleop", token, dict(press, seq=2))
        gateway.tick(.05)
        assert sim.speed > 0

        # Hold one live input, then fill both original admission windows.
        old = Future()
        app.pending.put((2, next(app.serial), old, "teleop", token, dict(press, seq=3)))
        for _ in range(95):
            with pytest.raises(TimeoutError):
                app.call("state", "", None)
        with pytest.raises(Full):
            app.call("teleop", token, dict(pressed=False, prepare=True, seq=4))
        for _ in range(32):
            with pytest.raises(TimeoutError):
                app.call("release", "stale", {})
        assert app.pending.qsize() == 128
        with pytest.raises(Full):
            app.call("release", "stale", {})
        with pytest.raises(TimeoutError):
            app.call("command", token, dict(action="stop", request_id="m45-stop"))
        first = app.pending.get_nowait()
        assert first[3] == "command"
        app._dispatch(first)
        assert first[2].result()
        assert patrol.state["reason"] == "STOP"
        while not app.pending.empty():
            app._dispatch(app.pending.get_nowait())
        with pytest.raises(ValueError):
            old.result()
        gateway.tick(.05)
        assert sim.speed == 0 and not gateway.motion and gateway.token == token
    finally:
        patrol.close()
