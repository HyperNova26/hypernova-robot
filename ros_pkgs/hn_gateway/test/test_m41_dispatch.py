# SPDX-License-Identifier: Apache-2.0
"""Force each SIM tick to fill its period without relying on wall-clock sleeps."""
from concurrent.futures import Future
from queue import PriorityQueue
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from hn_gateway import server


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
