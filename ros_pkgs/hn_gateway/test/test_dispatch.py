# SPDX-License-Identifier: Apache-2.0
"""Exercise the HTTP inbox, stop priority and cadence with a deterministic SIM clock."""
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


MS = 1_000_000


@pytest.fixture
def rig(monkeypatch):
    app = server.Server.__new__(server.Server)
    app.pending, app.serial = server._Inbox(), count()
    app.serve_forever = app.shutdown = app.server_close = Mock()
    world = SimpleNamespace(cadence=SimpleNamespace(next_ns=20*MS))
    stopped = server.threading.Event()
    clock = SimpleNamespace(now=10*MS)
    result = SimpleNamespace(app=app, world=world, stopped=stopped, clock=clock,
                             waits=[], events=[], incoming=[])
    monkeypatch.setattr(server, "time", SimpleNamespace(monotonic=lambda: clock.now/1e9))

    def wait_for(ready, timeout):
        assert len(result.waits) < 10
        if ready():
            return True
        ns = round(timeout*1e9)
        result.waits.append(ns)
        if result.incoming and result.incoming[0][0] <= clock.now+ns:
            clock.now, ops = result.incoming.pop(0)
            for priority, op in ops:
                # Simulate wakeup under the condition's already-held mutex.
                app.pending._put((priority, next(app.serial), Future(), op, "", {}))
            return True
        clock.now += ns
        return False

    def handle(op, *_):
        result.events.append((op, clock.now))

    monkeypatch.setattr(app.pending.not_empty, "wait_for", wait_for)
    app.gateway = SimpleNamespace(mode="SIM", sim=world, period=.02, speed=1, handle=handle)
    return result


def test_warmup_and_late_wake_follow_the_world_release_without_a_second_period(rig):
    def tick(dt):
        assert dt == .02
        rig.events.append(("tick", rig.clock.now))
        if len(rig.events) == 1:
            rig.clock.now += 47*MS  # next due at 40 ms, work returns at 67 ms
            rig.world.cadence.next_ns = 40*MS
        elif len(rig.events) == 2:
            # World skipped the obsolete 40 ms slot and stayed on its grid.
            rig.world.cadence.next_ns = 80*MS
        else:
            rig.stopped.set()

    rig.app.gateway.tick = tick
    rig.app.gateway.speed = 2  # an active cadence permits one step per release
    rig.app.run(rig.stopped)
    assert rig.events == [("tick", 20*MS), ("tick", 67*MS), ("tick", 80*MS)]
    assert rig.waits == [10*MS, 0, 13*MS]


def test_stop_can_wake_the_warmup_wait_and_withdrawals_overtake_a_due_tick(rig):
    rig.incoming = [(13*MS, [(0, "stop")]), (20*MS, [(2, "teleop"), (1, "release"), (0, "revoke")])]

    def tick(dt):
        rig.events.append(("tick", rig.clock.now))
        rig.stopped.set()

    rig.app.gateway.tick = tick
    rig.app.run(rig.stopped)
    assert rig.events == [("stop", 13*MS), ("revoke", 20*MS), ("release", 20*MS), ("tick", 20*MS)]
    assert rig.app.pending.get_nowait()[3] == "teleop"


def test_use_updated_cadence_and_drop_it_when_removed(rig):
    rig.world.cadence.next_ns = None

    def tick(dt):
        rig.events.append(rig.clock.now)
        if len(rig.events) == 1:
            rig.world.cadence = SimpleNamespace(next_ns=23*MS)
        elif len(rig.events) == 2:
            rig.world.cadence = None
        else:
            rig.stopped.set()

    rig.app.gateway.tick = tick
    rig.app.run(rig.stopped)
    assert rig.events == [10*MS, 23*MS, 43*MS]


@pytest.mark.parametrize("mode", ["MOCK", "SIM"])
def test_unpaced_profiles_keep_accelerated_substeps(rig, mode):
    rig.app.gateway.mode = mode
    rig.app.gateway.speed = 2
    if mode == "SIM":
        del rig.world.cadence

    def tick(dt):
        rig.events.append(rig.clock.now)
        if len(rig.events) == 4:
            rig.stopped.set()

    rig.app.gateway.tick = tick
    rig.app.run(rig.stopped)
    assert rig.events == [10*MS, 10*MS, 30*MS, 30*MS]
