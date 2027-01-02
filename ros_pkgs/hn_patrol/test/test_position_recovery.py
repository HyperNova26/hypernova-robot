# SPDX-License-Identifier: Apache-2.0
"""Absolute fixes, loss of position and single-use route approval."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

from hn_patrol import corridor, engine, recovery
from hn_patrol.absolute_fix import solve
from hn_patrol.engine import Observation
from hn_patrol.localization import PositionFix, PositionTracker
from hn_patrol.perception import Perception
from hn_patrol.recovery import RecoveryPatrol
from hn_patrol.route import CampusMap, FRAME
from sensor_plant import SensorPlant


ANCHORS = {"north": (-.7, 1.3), "east": (1.4, -.3), "west": (-1.1, -.9)}
ANCHOR_POSE = (.07, -.03, .113)
STAMP = 77.12


def campus(*, walls=True):
    grid = np.full((121, 121), 254, np.uint8)
    if walls:
        grid[36, 45:75] = 0
        grid[33, 76:94] = 0
        grid[50:84, 36] = 0
    road = np.ones_like(grid, dtype=bool)
    road[65:71, 85:95] = False
    return CampusMap(grid, road, [-6.05, -6.05, 0.], (0., 0.), {"synthetic": "m42"})


def observations(anchors=ANCHORS, pose=ANCHOR_POSE):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return [[name, (px-x)*c + (py-y)*s, (py-y)*c - (px-x)*s] for name, (px, py) in anchors.items()]


def ranges(grid, pose=ANCHOR_POSE):
    sensor = SensorPlant(grid, "reference", seed=42)
    sensor.pose[:] = pose
    return sensor._scan(0.)


@pytest.mark.parametrize("yaw", [.113, -.11, 3.124, -3.12])
def test_absolute_pose_has_no_dock_or_history_dependency(yaw):
    grid = campus()
    pose = (*ANCHOR_POSE[:2], yaw)
    obs = observations(pose=pose)
    obs[0][1] += .001
    obs[1][2] -= .001
    obs.reverse()
    result = solve(grid, ANCHORS, obs, ranges(grid, pose), STAMP)
    assert result.mode == "TRACKING" and result.matches >= 8
    assert result.time == result.fix == result.scan_time == STAMP
    assert math.dist(result.pose[:2], pose[:2]) <= .04
    assert abs(math.remainder(result.pose[2]-yaw, math.tau)) < .02
    result.predict(STAMP+.02, (0., 0., 0.))
    assert result.mode == "TRACKING" and result.time > STAMP


@pytest.mark.parametrize("bad", [0., -1, True, "1", None, float("inf"), float("nan"), 10**500])
def test_invalid_sensor_epoch(bad):
    grid = campus()
    with pytest.raises(ValueError, match="FIX_STAMP"):
        solve(grid, ANCHORS, observations(), ranges(grid), bad)


@pytest.mark.parametrize("damage", [
    lambda obs: obs.pop(),
    lambda obs: obs[0].pop(),
    lambda obs: obs[0].__setitem__(0, "unregistered"),
    lambda obs: obs[0].__setitem__(0, "east"),
    lambda obs: obs[0].__setitem__(0, []),
    lambda obs: obs[0].__setitem__(1, float("nan")),
    lambda obs: obs[0].__setitem__(1, True),
    lambda obs: obs[0].__setitem__(2, "0.3"),
    lambda obs: obs[0].__setitem__(2, 3.1),
    lambda obs: obs[0].__setitem__(2, obs[0][2]+.03),
    lambda obs: obs[0].__setitem__(2, -obs[0][2]),
])
def test_invalid_observation_is_not_discarded_to_fit_a_subset(damage):
    grid, obs = campus(), observations()
    damage(obs)
    with pytest.raises(ValueError, match="ANCHOR_"):
        solve(grid, ANCHORS, obs, ranges(grid), STAMP)


@pytest.mark.parametrize("anchors", [
    {"a": (1., 1.), "b": (1., 1.), "c": (-1., -1.)},
    {"a": (1., 1.), "b": (.1, .101), "c": (-1., -1.)},
    {"a": (1., 1.), "b": (1., 1.01), "c": (1.01, 1.)},
])
def test_ambiguous_reference_geometry(anchors):
    grid = campus()
    with pytest.raises(ValueError, match="ANCHOR_"):
        solve(grid, anchors, observations(anchors), ranges(grid), STAMP)


@pytest.mark.parametrize("bias", [.04, .11, 1.5, math.pi])
def test_internally_consistent_wrong_heading_is_vetoed_by_scan(bias):
    grid = campus()
    obs = observations(pose=(*ANCHOR_POSE[:2], ANCHOR_POSE[2]+bias))
    with pytest.raises(ValueError, match="SCAN_MAP_CONFLICT"):
        solve(grid, ANCHORS, obs, ranges(grid), STAMP)


@pytest.mark.parametrize("damage", ["missing", "invalid", "encoder", "deleted", "phantom", "obstacle"])
def test_scan_is_required_in_both_directions(damage):
    grid = campus()
    scan = ranges(grid)
    if damage == "missing":
        scan = scan[:-1]
    elif damage == "invalid":
        scan = scan.tolist()
        scan[13] = True
    elif damage == "encoder":
        scan = np.roll(scan, 90)
    elif damage == "deleted":
        scan[scan.argmin()] = 3.
    elif damage == "phantom":
        scan[90] = 2.5
    elif damage == "obstacle":
        scan[0] = .6
    with pytest.raises(ValueError, match="SCAN_|OBSTACLE_BLOCKED"):
        solve(grid, ANCHORS, observations(), scan, STAMP)


def test_unmapped_road_mask_is_not_a_landmark():
    grid = campus(walls=False)
    with pytest.raises(ValueError, match="SCAN_INSUFFICIENT"):
        solve(grid, ANCHORS, observations(), ranges(grid), STAMP)


def test_landmarks_on_the_wrong_side_of_a_keepout_do_not_authorize_a_fix():
    grid = campus()
    pose = (2.8, -.8, 0.)
    anchors = {key: (x+pose[0], y+pose[1]) for key, (x, y) in ANCHORS.items()}
    with pytest.raises(ValueError, match="ANCHOR_POSITION"):
        solve(grid, anchors, observations(anchors, pose), ranges(grid, pose), STAMP)


POSE = (.7, 0., .04)


class LostRun:
    """Lose the estimate after W1. Keep SIM, mission and receipt clocks distinct."""
    def __init__(self, path):
        self.path, self.grid = path, campus()
        self.now, self.steady, self.stamp = 100., 30., .02
        self.estimator = Perception(self.grid, POSE, bidirectional=True, independent_position=True)
        self.estimator.measure(self.stamp, (0., 0., 0.), ranges(self.grid, POSE),
                               position=self.sample(POSE))
        for step in range(2, 17):
            self.stamp = step/50
            self.estimator.measure(self.stamp, (0., 0., 0.), ranges(self.grid, POSE) if step % 5 == 1 else None)
        assert self.estimator.status(self.stamp)["position_age_ms"] == 300
        assert self.estimator.localizer.mode == "LOST"
        p = self.p = self.open()
        p.tick(Observation(0., 0.))
        saved = p.command("save", "save", name="test", points=[
            dict(name="W1", x=.6, y=0., required=True, inspect=False),
            dict(name="W2", x=1.7, y=0., required=True, inspect=True)])
        p.command("approve", "approve", **saved)
        p.command("enqueue", "enqueue", route_id=saved["route_id"])
        p.command("arm", "arm")
        goal = p.tick(Observation(0., 0.))
        self.run = goal["run_id"]
        assert goal["name"] == "W1" and p.arrive(goal["id"], self.run, 1)
        p.tick(Observation(.6, 0.))
        self.goal = p.tick(Observation(.6, 0.))
        assert self.goal["name"] == "W2"
        self.tick(nav_fault="LOCALIZATION_LOST")
        assert p.state["lost"]

    def open(self):
        return RecoveryPatrol(self.path, self.grid, anchors=ANCHORS, clock=lambda: self.now)

    def tick(self, pose=POSE, **fields):
        self.now += .01
        self.steady += .01
        return self.p.tick(Observation(*pose, **fields))

    def sample(self, pose):
        return PositionFix(round(self.stamp*1e9), self.grid.version, FRAME, "trunk", "TRACKING", pose)

    def frame(self, pose=POSE, *, scope=None, transform=lambda fix: fix):
        scan = ranges(self.grid, pose)
        for i in range(5):
            self.now += .02
            self.steady += .02
            self.stamp += .02
            self.estimator.measure(self.stamp, (0., 0., 0.), scan if i == 4 else None,
                                   position=transform(self.sample(pose)) if i == 4 else None)
        self.p.position.observe(self.estimator, self.p.scope() if scope is None else scope, self.now,
                                self.stamp, observations(pose=pose), scan)

    def fix(self):
        for _ in range(5):
            self.frame()
            self.tick()
        assert self.p.position_current()
        return self.p.position.token

    def review(self):
        token = self.fix()
        self.p.command("confirm", "confirm_position", token=token)
        assert self.tick() is None
        return self.p.snapshot()["detour"]["token"]


@pytest.fixture
def lost(tmp_path, monkeypatch):
    fixture = LostRun(tmp_path/"patrol.db")
    clock = SimpleNamespace(monotonic=lambda: fixture.steady)
    for module in (corridor, engine, recovery):
        monkeypatch.setattr(module, "time", clock)
    try:
        yield fixture
    finally:
        fixture.p.close()


def test_reinitialize_only_after_three_frames_and_require_five_to_review(lost):
    p, estimator = lost.p, lost.estimator
    previous, guard = estimator.localizer, estimator.guard
    with pytest.raises(ValueError, match="INDEPENDENT_POSITION_REQUIRED"):
        p.relocalize(lost.now, ranges(lost.grid, POSE))
    for n in range(1, 6):
        lost.frame()
        lost.tick()
        assert (estimator.localizer is previous) == (n < 3)
        assert estimator.guard is guard and bool(p.position.token) == (n == 5)
        assert p.state["phase"] == "HELD" and not p.state["goal"] and not p.snapshot()["detour"]
    assert estimator.localizer.mode == "TRACKING" and p.position.matches >= 8
    assert isinstance(estimator.localizer, PositionTracker)


@pytest.mark.parametrize("damage", [
    None, {"stamp_ns": 20_000_000}, {"map_version": "other"}, {"status": "LOST"},
    {"pose": (.7, 0., .16)}, {"pose": (.8, 0., .04)},
])
def test_survey_and_clear_scans_cannot_replace_lost_position_stream(lost, damage):
    from dataclasses import replace
    old = lost.estimator.localizer
    for _ in range(5):
        lost.frame(transform=lambda sample: None if damage is None else replace(sample, **damage))
        lost.tick()
        assert lost.estimator.localizer is old and old.mode == "LOST"
        assert lost.p.position.samples == 0 and not lost.p.position_current()
        assert lost.p.state["phase"] == "HELD" and not lost.p.state["goal"]
    assert lost.fix() and lost.estimator.localizer is not old


def test_second_position_outage_after_recovery_preserves_the_300_ms_veto(lost):
    lost.review()
    for _ in range(3):
        lost.frame(transform=lambda sample: None)
        lost.tick()
    assert lost.estimator.status(lost.stamp)["reason"] == "LOCALIZATION_LOST"
    assert not lost.p.state.get("confirmed_position") and not lost.p.snapshot()["detour"]


def test_two_distinct_approvals_restart_only_the_unfinished_leg(lost):
    p = lost.p
    token = lost.fix()
    with pytest.raises(ValueError, match="LOCALIZATION_LOST"):
        p.command("no-position", "resume")
    p.command("confirm", "confirm_position", token=token)
    assert not p.state["goal"] and p.state["lost"] and not p.snapshot()["detour"]
    assert lost.tick() is None
    review = p.snapshot()["detour"]
    assert review["kind"] == "RELOCALIZED" and review["name"] == "W2"
    for action, args in (("return", {}), ("resume", {}), ("resume", {"detour_token": token})):
        with pytest.raises(ValueError):
            p.command("denied", action, **args)
        assert p.state["phase"] == "HELD" and p.state["attempt"] == 1 and not p.state["goal"]
    p.command("approve-route", "resume", run_id=lost.run, expected_queue_version=p.state["queue_version"],
              detour_token=review["token"])
    next_goal = lost.tick()
    assert next_goal["id"] != lost.goal["id"] and next_goal["name"] == "W2"
    assert next_goal["run_id"] == lost.run and next_goal["attempt"] == 2
    assert not p.arrive(lost.goal["id"], lost.run, 1)
    assert not p.position_current() and not p.state.get("confirmed_position")
    assert p.rows("SELECT name,attempt FROM visits") == [{"name": "W1", "attempt": 1}]


@pytest.mark.parametrize("change,reason", [
    (dict(token="old"), "POSITION_CHANGED"),
    (dict(run_id="old-run"), "RUN_CHANGED"),
    (dict(expected_queue_version=-1), "QUEUE_VERSION"),
])
def test_old_confirmation_cannot_release_the_run(lost, change, reason):
    params = dict(token=lost.fix(), run_id=lost.run, expected_queue_version=lost.p.state["queue_version"])
    params.update(change)
    with pytest.raises(ValueError, match=reason):
        lost.p.command("old", "confirm_position", **params)
    assert not lost.p.state.get("confirmed_position") and not lost.p.snapshot()["detour"]


@pytest.mark.parametrize("clock,base", [("now", "captured"), ("steady", "received")])
@pytest.mark.parametrize("delta", [recovery.TTL+.001, -.001])
def test_expired_or_rewound_clock_blocks_an_existing_review(lost, clock, base, delta):
    token = lost.review()
    setattr(lost, clock, getattr(lost.p.position, base)+delta)
    assert not lost.p.position_current()
    with pytest.raises(ValueError, match="LOCALIZATION_LOST"):
        lost.p.command("late", "resume", detour_token=token)


@pytest.mark.parametrize("change", [-.1, 0., .05])
def test_old_duplicate_or_unobserved_scan_discards_the_proof(lost, change):
    lost.fix()
    proof = lost.p.position
    proof.observe(lost.estimator, lost.p.scope(), lost.now, lost.stamp+change, observations(pose=POSE),
                  ranges(lost.grid, POSE))
    assert proof.reason == "SCAN_STALE" and proof.samples == 0 and not proof.token


@pytest.mark.parametrize("pose", [(.85, 0., .04), (.7, 0., .2)])
def test_individually_plausible_frames_must_agree(lost, pose):
    lost.fix()
    lost.frame(pose)
    proof = lost.p.position
    assert not proof.token and proof.reason == "POSITION_DISAGREEMENT"


def test_new_scope_requires_a_whole_new_series(lost):
    lost.fix()
    lost.frame(scope=("other",))
    assert lost.p.position.samples == 1 and not lost.p.position_current()
    lost.frame()
    assert lost.p.position.samples == 1 and not lost.p.position_current()


@pytest.mark.parametrize("source", ["fault", "nav_fault"])
def test_loss_before_position_confirmation_invalidates_the_offer(lost, source):
    token = lost.fix()
    lost.tick(**{source: "LOCALIZATION_LOST"})
    assert not lost.p.position_current() and lost.p.position.samples == 0
    with pytest.raises(ValueError, match="POSITION_CHANGED"):
        lost.p.command("old-offer", "confirm_position", token=token)


def test_m1_held_waits_for_explicit_reassessment_without_losing_the_fix(lost):
    p = lost.p
    token = lost.fix()
    assert lost.tick(safe=False, fault="HELD", stopped=False) is None
    p.command("confirm", "confirm_position", token=token)
    assert lost.tick(safe=False, fault="HELD", stopped=False) is None
    assert p.position_current() and p.state["confirmed_position"] == token
    assert not p.snapshot()["detour"] and not p.state["goal"]
    with pytest.raises(ValueError, match="LOCALIZATION_LOST"):
        p.command("premature", "resume")
    assert lost.tick() is None
    assert p.snapshot()["detour"]["kind"] == "RELOCALIZED" and not p.state["goal"]


def test_no_route_until_m1_has_observed_the_corrected_pose_at_rest(lost):
    p = lost.p
    for _ in range(3):
        lost.frame()
    p.tick(Observation(*POSE))
    assert p._observed_at == p.position.installed
    lost.frame()
    lost.frame()
    p.command("position", "confirm_position", token=p.position.token)
    assert not p._recoverable()
    assert lost.tick(command=(.1, 0., 0.)) is None
    assert not p._recoverable() and not p.snapshot()["detour"]
    assert lost.tick() is None and p.snapshot()["detour"]


@pytest.mark.parametrize("path", [
    [[.7, 0.], [1.6, 0.]],                     # wrong endpoint
    [[.7, 0.], [1., .8], [1.7, 0.]],           # leaves the approved corridor
    [[.9, 0.], [1.7, 0.]],                     # skips the re-entry segment
])
def test_invalid_rejoin_path_is_never_offered(lost, path):
    p = lost.p
    p._plan_detour = lambda *_: path
    p.command("confirm", "confirm_position", token=lost.fix())
    assert lost.tick() is None and p.state["reason"] == "INTERVENTION"
    assert not p.snapshot()["detour"] and not p.state["goal"]


def test_owner_change_discards_position_and_path_tokens(lost):
    p = lost.p
    route = lost.review()
    token = p.position.token
    p.abandon_fix("DISCONNECTED")
    assert not p.state.get("confirmed_position") and not p.snapshot()["detour"]
    assert p.position.reason == "DISCONNECTED" and lost.tick() is None
    with pytest.raises(ValueError, match="POSITION_CHANGED"):
        p.command("old-fix", "confirm_position", token=token)
    new_token = lost.fix()
    assert new_token != token
    p.command("new-fix", "confirm_position", token=new_token)
    assert lost.tick() is None and p.snapshot()["detour"]["token"] != route
    with pytest.raises(ValueError, match="DETOUR_APPROVAL_REQUIRED"):
        p.command("old-route", "resume", detour_token=route)


@pytest.mark.parametrize("failure", ["expired", "conflict"])
def test_lost_evidence_requires_and_allows_a_fresh_confirmation(lost, failure):
    p = lost.p
    route = lost.review()
    old = p.position.token
    if failure == "expired":
        lost.steady += recovery.TTL
    else:
        lost.frame((.85, 0., .04))
    assert lost.tick() is None and not p.state.get("confirmed_position")
    assert not p.snapshot()["detour"] and not p.position_current()
    token = lost.fix()
    assert token != old
    p.command("reconfirm", "confirm_position", token=token)
    assert lost.tick() is None and p.snapshot()["detour"]["token"] != route


@pytest.mark.parametrize("change", ["map", "deleted", "edited", "moved", "battery", "new_loss", "m1_loss"])
def test_stale_route_or_pose_cannot_resume(lost, change):
    p = lost.p
    token = lost.review()
    if change == "map":
        p.map.version = "other"
    elif change == "deleted":
        p.write("UPDATE routes SET approved=0")
    elif change == "edited":
        p.state["detour"]["path"][-1][0] += .1
    elif change == "moved":
        lost.tick((.9, 0., .04))
    elif change == "battery":
        lost.tick(soc=.1)
    else:
        lost.tick(**{"nav_fault" if change == "new_loss" else "fault": "LOCALIZATION_LOST"})
        assert not p.position_current() and not p.state.get("confirmed_position")
        lost.tick()
    with pytest.raises(ValueError):
        p.command("resume-old", "resume", detour_token=token)
    assert p.state["queue_state"] == "HELD" and p.state["attempt"] == 1 and not p.state["goal"]


@pytest.mark.parametrize("action", ["cancel", "stop"])
def test_stop_revokes_review_without_overwriting_pending_cancellation(lost, action):
    p = lost.p
    lost.review()
    p.command("stop", action)
    assert p.state["phase"] == "STOPPING" and p.state["cancel_reason"]
    assert not p.position.token and not p.state.get("confirmed_position") and not p.state["detour"]
    lost.tick(safe=False, fault="HELD", stopped=False)
    assert p.state["phase"] == "STOPPING" and not p.state["goal"]
    lost.tick()
    assert p.report(lost.run)["run"]["status"] == "CANCELED"


def test_restart_discards_both_approvals_even_when_receipt_is_replayed(lost):
    route = lost.review()
    token = lost.p.position.token
    lost.p.close()
    p = lost.p = lost.open()
    assert p.command("confirm", "confirm_position", token=token) == {"ok": True}
    assert lost.tick() is None and not p.snapshot()["detour"] and not p.position_current()
    assert not p.state.get("confirmed_position") and p.state["lost"] and p.state["run_id"] == lost.run
    with pytest.raises(ValueError, match="POSITION_CHANGED"):
        p.command("again", "confirm_position", token=token)
    with pytest.raises(ValueError, match="LOCALIZATION_LOST"):
        p.command("stale-route", "resume", detour_token=route)
