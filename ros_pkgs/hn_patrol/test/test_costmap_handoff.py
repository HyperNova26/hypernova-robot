# SPDX-License-Identifier: Apache-2.0
"""Exercise the executor/control boundary without ROS or a running simulator."""
from concurrent.futures import ThreadPoolExecutor
from queue import SimpleQueue
from threading import Event, get_ident
from types import SimpleNamespace

import pytest

from campus_runtime import CampusMonitor
from hn_patrol.campus_guard import CampusGuard
from test_campus_guard import NS, grid, writer
from test_route import bundle, terrain_case


class Inbox:
    def __init__(self):
        self.pending = SimpleQueue()

    def put(self, callback, *args):
        self.pending.put((callback, args))

    def apply(self):
        callback, args = self.pending.get_nowait()
        callback(*args)


@pytest.fixture
def receiver(terrain_case, monkeypatch):
    campus, pixels, _ = terrain_case
    monitor = CampusMonitor.__new__(CampusMonitor)
    monitor.guard = CampusGuard(campus)
    monitor.inputs = SimpleNamespace(freeze=None)
    monitor.received = monitor.last_received_stamp_ns = 0
    monitor.proof = {}
    world = monitor.world = SimpleNamespace(inbox=Inbox(), steps=700, ms=100, endpoint=writer(),
                                            x=campus.station[0], y=campus.station[1])
    monitor._writers = lambda: [world.endpoint]
    monkeypatch.setattr('campus_runtime.time', SimpleNamespace(monotonic_ns=lambda: world.ms * 10**6))
    monkeypatch.setattr('hn_patrol.campus_guard._ms', lambda: world.ms)
    return monitor, world, pixels


def test_control_can_poll_while_receiver_validates_then_install_detached_grid(receiver, monkeypatch):
    monitor, world, pixels = receiver
    monitor.receive(grid(pixels))
    assert monitor.received == monitor.last_received_stamp_ns == 0
    assert monitor.proof == {} and monitor.guard.grid is None
    world.inbox.apply()
    assert monitor.status()['ready']
    before = monitor.proof
    entered, release = Event(), Event()
    owner = get_ident()
    validate = monitor.guard.campus.check_nav2_costmap

    def slow_validate(msg):
        assert get_ident() != owner
        entered.set()
        assert release.wait(5)
        return validate(msg)

    monkeypatch.setattr(monitor.guard.campus, 'check_nav2_costmap', slow_validate)
    pixels[60, 82] = 100
    point = monitor.guard.campus.pixel_to_world((82, 60))
    msg = grid(pixels, 15)
    world.steps, world.ms = 750, 1100
    with ThreadPoolExecutor(max_workers=1) as pool:
        future = pool.submit(monitor.receive, msg)
        try:
            assert entered.wait(5)
            world.steps, world.ms = 751, 1140
            assert monitor.status()['ready'] and monitor.guard.clear(*point)
        finally:
            release.set()
        future.result(timeout=5)
    assert monitor.received == 1 and monitor.last_received_stamp_ns == 14*NS
    assert monitor.proof is before and monitor.guard.clear(*point)
    msg.header.stamp.sec = 16
    msg.data[(100-60)*101+82] = 0
    world.inbox.apply()
    assert monitor.status()['ready'] and monitor.guard.age_ms == 40
    assert monitor.received == 2 and monitor.last_received_stamp_ns == 15*NS
    assert monitor.proof['stamp_ns'] == 15*NS and monitor.guard.grid.header.stamp.sec == 15
    assert not monitor.guard.clear(*point)
    world.ms = 3600
    assert not monitor.guard.clear(*point) and monitor.guard.reason == 'NAV2_COSTMAP_STALE'


@pytest.mark.parametrize('steps,ms,stamp,reason', [
    (700, 2600, 14, 'NAV2_COSTMAP_STALE'),
    (825, 100, 14, 'NAV2_COSTMAP_STALE'),
    (750, 1100, 15, 'NAV2_COSTMAP_STAMP'),
    (699, 100, 14, 'NAV2_CLOCK_INVALID'),
    (700, 99, 14, 'NAV2_CLOCK_INVALID'),
])
def test_delayed_startup_never_refreshes_or_repairs_bad_input(receiver, steps, ms, stamp, reason):
    monitor, world, pixels = receiver
    monitor.receive(grid(pixels, stamp))
    world.steps, world.ms = steps, ms
    world.inbox.apply()
    assert monitor.guard.reason == reason and monitor.guard.grid is None
    assert not monitor.guard.latched and monitor.received == 0


@pytest.mark.parametrize('fault,reason', [
    ('writer', 'NAV2_COSTMAP_WRITER'),
    ('malformed', 'NAV2_COSTMAP_GEOMETRY'),
    ('header', 'NAV2_COSTMAP_INVALID'),
    ('replay', 'NAV2_COSTMAP_REPLAY'),
    ('gap', 'NAV2_COSTMAP_STALE'),
    ('rewind', 'NAV2_CLOCK_INVALID'),
])
def test_fault_remains_latched_even_if_valid_grid_queued_behind_it(receiver, fault, reason):
    monitor, world, pixels = receiver
    monitor.receive(grid(pixels))
    world.inbox.apply()
    world.steps, world.ms = 750, 1100
    msg = grid(pixels, 14 if fault == 'replay' else 15)
    if fault == 'writer':
        world.endpoint = writer(2)
    elif fault == 'malformed':
        msg.header.frame_id = 'odom'
    elif fault == 'header':
        del msg.header
    elif fault == 'gap':
        world.ms = 2600
    elif fault == 'rewind':
        world.ms = 99
    monitor.receive(msg)
    world.endpoint.endpoint_gid[:] = writer().endpoint_gid
    world.steps, world.ms = 800, max(world.ms, 2100)
    monitor.receive(grid(pixels, 16))
    assert not monitor.guard.latched and monitor.received == 1
    world.inbox.apply()
    world.inbox.apply()
    assert monitor.guard.latched and monitor.guard.reason == reason
    assert monitor.received == 1 and monitor.last_received_stamp_ns == 16*NS
    assert monitor.guard.grid is None and not monitor.status()['ready']
