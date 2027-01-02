# SPDX-License-Identifier: Apache-2.0
"""Range-to-reapproval tests. Replace the ROS tick, never the safety or mission logic."""
from contextlib import closing
from types import SimpleNamespace

import numpy as np
import pytest

from hn_gateway.patrol_gateway import PatrolGateway, PilotGateway
from hn_patrol.engine import Observation
from hn_patrol.localization import ANGLES, MOUNT_X, RANGE_M, PositionFix
from hn_patrol.patrol_scan import ScanClosures
from hn_patrol.perception import Perception
from hn_patrol.route import FRAME, CampusMap
from hn_patrol.sim_mission import drawn_patrol


A, B = (1.35, 1.025), (1.80, -.75)


def ranges(*posts):
    """Nearest intersection with any 22 cm post, in the stationary sensor frame."""
    distances = np.full_like(ANGLES, RANGE_M)
    for x, y in posts:
        dx = x-MOUNT_X
        along = dx*np.cos(ANGLES) + y*np.sin(ANGLES)
        cross = dx*np.sin(ANGLES) - y*np.cos(ANGLES)
        hit = (along > 0) & (np.abs(cross) <= .22)
        distances[hit] = np.minimum(distances[hit], along[hit] - np.sqrt(.22**2-cross[hit]**2))
    return distances


@pytest.fixture
def campus():
    grid = np.full((161, 161), 254, np.uint8)
    return CampusMap(grid, np.ones_like(grid, dtype=bool), [-8.05, -8.05, 0.],
                     (0., 0.), {"synthetic": "scan-closures"})


@pytest.mark.parametrize("continuation", [None, [[0., 0.], [2., 0.]]])
def test_one_scan_checks_retreat_even_when_continuation_is_absent(campus, continuation):
    scanner = ScanClosures(campus)
    estimate = SimpleNamespace(last_scan=1., localizer=SimpleNamespace(
        mode="TRACKING", last_ns=10**9, pose=(0., 0., 0.)))
    retreat = [[0., 0.], [0., 2.]]
    # The post at (1,1) lies only on the imaginary chord between both ends.
    update = scanner.observe(1., estimate, ranges((1., 1.), (0., 1.65)), continuation, [], retreat=retreat)
    assert len(update["added"]) == 1
    assert update["disks"][0][:2] == pytest.approx([0., 1.65], abs=.09)


@pytest.mark.parametrize("approved", [False, True])
def test_blocked_proposal_or_second_closure_and_observed_reopen(campus, monkeypatch, approved):
    step = 0
    pose = (0., 0., 0.)
    obs = Observation(*campus.station)
    est = Perception(campus, pose, independent_position=True, bidirectional=True)
    scanner = ScanClosures(campus)
    gateway = PatrolGateway.__new__(PatrolGateway)
    gateway.sim = SimpleNamespace(sensors=SimpleNamespace())
    with closing(drawn_patrol(":memory:", campus, clock=lambda: 100. + step/50)) as patrol:
        gateway.patrol = patrol
        # Drive the actual gateway with a stationary 50 Hz observation instead of ROS.
        monkeypatch.setattr(PilotGateway, "tick", lambda self, dt: self.patrol.tick(obs))

        def frames(n, *posts):
            nonlocal step
            for _ in range(n*5):
                step += 1
                t = step/50
                scan = ranges(*posts) if step % 5 == 0 else None
                pos = None if scan is None else PositionFix(
                    round(t*1e9), campus.version, FRAME, "trunk", "TRACKING", pose)
                est.measure(t, (0., 0., 0.), scan, position=pos)
                state = patrol.state
                route = state["goal"] or state.get("detour")
                gateway.sim.sensors.closure_update = scanner.observe(
                    t, est, scan, route and route["path"], state.get("scan_exclusions", []))
                gateway.tick(.02)

        patrol.tick(obs)
        route = patrol.command("save", "save", name="repeat",
                               points=[dict(name="W1", x=2.55, y=0., original=[[1.35, .28]])])
        patrol.command("approve", "approve", **route)
        patrol.command("queue", "enqueue", route_id=route["route_id"])
        patrol.command("arm", "arm")
        original = patrol.tick(obs)
        frames(1, A)
        assert patrol.state["phase"] == "WAIT_CLEAR"
        frames(32, A)
        first = patrol.state["detour"]
        assert first["kind"] == "DETOUR" and len(first["obstacles"]) == 1
        if approved:
            patrol.command("accept", "resume", detour_token=first["token"])
            frames(1, A)
            assert patrol.state["goal"]["attempt"] == 2
        frames(1, A, B)
        assert len(patrol.state["exclusions"]) == 2
        assert not patrol.state["detour"] and not patrol.state["goal"]
        frames(32, A, B)
        assert patrol.state["reason"] == "INTERVENTION"
        frames(5, B)  # Just 400 ms from the first unobstructed A observation.
        assert len(patrol.state["exclusions"]) == 2
        frames(1, B)
        remaining, = patrol.state["exclusions"]
        assert np.linalg.norm(np.asarray(remaining[:2]) - B) < .09
        frames(7)
        assert not patrol.state["exclusions"] and not patrol.state["goal"]
        review = patrol.state["detour"]
        assert review["kind"] == "REJOIN" and review["token"] != first["token"]
        with pytest.raises(ValueError, match="DETOUR_APPROVAL_REQUIRED"):
            patrol.command("stale", "resume", detour_token=first["token"])
        patrol.command("fresh", "resume", detour_token=review["token"])
        resumed = patrol.tick(obs)
        assert resumed["path"] == original["path"] and resumed["run_id"] == original["run_id"]
        events = patrol.report(original["run_id"])["events"]
        assert [len(e["detail"]["obstacles"]) for e in events if e["kind"] == "EXCLUSIONS"] == [1, 2, 1, 0]


def test_explicit_closure_survives_sensor_clearance(campus):
    with closing(drawn_patrol(":memory:", campus)) as patrol:
        manual, scan = [1., 1., .3], [1.5, 2., .31]
        patrol.set_exclusions([manual])
        patrol.set_exclusions([scan], sensed=True)
        assert patrol.snapshot()["exclusions"] == [manual, scan]
        patrol.set_exclusions([], sensed=True)
        assert patrol.snapshot()["exclusions"] == [manual]
