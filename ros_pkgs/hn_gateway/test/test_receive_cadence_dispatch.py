# SPDX-License-Identifier: Apache-2.0
"""Exercise the gateway wait and priority heap without sockets or real sleeps."""
from concurrent.futures import Future
from itertools import count
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from hn_gateway import server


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
