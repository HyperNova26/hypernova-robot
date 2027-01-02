# SPDX-License-Identifier: Apache-2.0
"""Live cost updates, crossing events and combined campus hazards."""
import json
import math
import os
import time
from types import SimpleNamespace as Obj

import numpy as np
import pytest

from campus_runtime import CampusMonitor
from hn_patrol.campus_guard import CampusGuard, MAX_AGE_MS
from hn_patrol.route import CampusMap
from sim_scenarios.moving_obstacle import MovingObstacle
from test_obstacle import FlatScanner, attitude
from test_route import bundle, costmap_message, terrain_case  # Register both grid fixtures with pytest.


NS = 1_000_000_000


def writer(gid=1):
    return Obj(node_name='global_costmap', node_namespace='/global_costmap',
               endpoint_gid=[gid] * 16)


def grid(pixels, sec=14):
    msg = costmap_message(pixels)
    msg.header.stamp.sec, msg.header.stamp.nanosec = sec, 0
    return msg


@pytest.fixture
def live(terrain_case):
    campus, pixels, _ = terrain_case
    guard = CampusGuard(campus)
    assert guard.receive(grid(pixels), [writer()], sim_ns=14*NS, now_ms=100)
    assert guard.reason == 'READY' and not guard.latched and guard.age_ms == 0
    return guard, pixels


def test_startup_waits_for_a_complete_grid(terrain_case):
    campus, pixels, _ = terrain_case
    with pytest.raises(ValueError, match='SIM_NOGO_REQUIRED'):
        CampusGuard(CampusMap.synthetic())
    guard = CampusGuard(campus)
    assert guard.age_ms is None and not guard.clear(*campus.station)
    assert not guard.ready([], sim_ns=0, now_ms=0)
    assert not guard.receive(grid(pixels[:3]), [writer()], sim_ns=14*NS, now_ms=10)
    partial = pixels.copy()
    partial[37, 70] = 0
    assert not guard.receive(grid(partial), [writer()], sim_ns=14*NS, now_ms=20)
    assert guard.reason == 'NAV2_SIM_NOGO_MISMATCH' and not guard.latched
    assert guard.grid is guard.evidence is None
    msg = grid(pixels, 15)
    assert guard.receive(msg, [writer()], sim_ns=15*NS, now_ms=30)
    assert guard.grid is msg and guard.evidence == campus.check_nav2_costmap(msg)
    assert guard.clear(*campus.station)


@pytest.mark.parametrize('stamp', [0, 11, 15])
def test_bad_initial_stamp_never_arms(terrain_case, stamp):
    campus, pixels, _ = terrain_case
    guard = CampusGuard(campus)
    assert not guard.receive(grid(pixels, stamp), [writer()], sim_ns=14*NS, now_ms=0)
    assert not guard.ready([writer()], sim_ns=14*NS, now_ms=1)
    assert not guard.latched


@pytest.mark.parametrize('fault', ['missing', 'duplicate', 'restart', 'name', 'namespace', 'empty', 'null'])
def test_discovery_loss_or_writer_change_latches(live, fault):
    guard, pixels = live
    bad = writer()
    writers = [bad]
    if fault == 'missing':
        writers = []
    elif fault == 'duplicate':
        writers.append(writer(2))
    elif fault == 'restart':
        writers = [writer(2)]
    elif fault == 'name':
        bad.node_name = 'map_server'
    elif fault == 'namespace':
        bad.node_namespace = '/'
    elif fault == 'empty':
        bad.endpoint_gid = []
    else:
        bad.endpoint_gid = bytes(16)
    assert not guard.ready(writers, sim_ns=14*NS, now_ms=101)
    assert guard.latched and guard.reason == 'NAV2_COSTMAP_WRITER'
    assert not guard.receive(grid(pixels, 15), [writer()], sim_ns=15*NS, now_ms=1100)
    assert guard.grid is guard.evidence is None and not guard.clear(*guard.campus.station)


@pytest.mark.parametrize('sim_ms,wall_ms', [(2500, 1), (1, 2500), (3000, 3000)])
def test_each_clock_can_expire_and_polling_does_not_refresh(live, sim_ms, wall_ms):
    guard, _ = live
    for elapsed in range(20):
        assert guard.ready([writer()], sim_ns=14*NS, now_ms=100)
    assert guard.ready([writer()], sim_ns=14*NS + min(sim_ms, 2499)*10**6,
                       now_ms=100 + min(wall_ms, 2499))
    assert guard.age_ms == 2499
    assert not guard.ready([writer()], sim_ns=14*NS + sim_ms*10**6, now_ms=100 + wall_ms)
    assert guard.reason == 'NAV2_COSTMAP_STALE' and guard.latched
    assert not guard.clear(*guard.campus.station)


def test_grid_expiry_between_admission_and_position_check_is_not_a_collision(live, monkeypatch):
    guard, _ = live
    assert guard.ready([writer()], sim_ns=14*NS, now_ms=101)
    assert guard.position_fault(*guard.campus.station) == ""
    assert guard.position_fault(*guard.campus.pixel_to_world((70, 37))) == "NAV2_POSITION_BLOCKED"
    monkeypatch.setattr("hn_patrol.campus_guard._ms", lambda: guard._wall_deadline)
    assert guard.position_fault(*guard.campus.station) == "NAV2_COSTMAP_STALE"
    assert guard.latched and not guard.clear(*guard.campus.station)
    assert guard.first_block is None


@pytest.mark.parametrize('sim_ns,now', [(14*NS-1, 101), (14*NS, 99), (None, 100), (14*NS, True)])
def test_invalid_clock_or_rewind(live, sim_ns, now):
    guard, _ = live
    assert not guard.ready([writer()], sim_ns=sim_ns, now_ms=now)
    assert guard.reason == 'NAV2_CLOCK_INVALID' and guard.latched


@pytest.mark.parametrize('stamp,now,reason', [
    (13, 1100, 'NAV2_COSTMAP_REPLAY'), (14, 1100, 'NAV2_COSTMAP_REPLAY'),
    (16, 1100, 'NAV2_COSTMAP_STAMP'), (15, 2600, 'NAV2_COSTMAP_STALE'),
])
def test_new_callback_cannot_conceal_an_expired_or_replayed_grid(live, stamp, now, reason):
    guard, pixels = live
    assert not guard.receive(grid(pixels, stamp), [writer()], sim_ns=15*NS, now_ms=now)
    assert guard.reason == reason and guard.latched
    assert not guard.ready([writer()], sim_ns=15*NS, now_ms=now)


@pytest.mark.parametrize('fault', ['keepout', 'terrain', 'frame', 'revision', 'writer'])
def test_invalid_replacement_cannot_use_last_valid_grid(live, fault):
    guard, pixels = live
    if fault == 'terrain':
        pixels[37, 70] = 0
    if fault == 'keepout':
        pixels[25, 50] = 99
    msg = grid(pixels, 15)
    if fault == 'frame':
        msg.header.frame_id = 'odom'
    if fault == 'revision':
        guard.campus.version = 'replaced'
    endpoint = writer(2 if fault == 'writer' else 1)
    assert not guard.receive(msg, [endpoint], sim_ns=15*NS, now_ms=1100)
    assert guard.latched and guard.grid is None and not guard.clear(*guard.campus.station)


@pytest.mark.parametrize('value', [-1, 100])
def test_dynamic_footprint_and_vertical_orientation(live, value):
    guard, pixels = live
    m = guard.campus
    point = m.pixel_to_world((82, 60))
    near = m.pixel_to_world((76, 60))
    opposite = m.pixel_to_world((82, 40))
    assert guard.clear(*point) and guard.clear(*near)
    pixels[60, 82] = value
    msg = grid(pixels, 15)
    assert guard.receive(msg, [writer()], sim_ns=15*NS+20_000_000, now_ms=1100)
    assert guard.age_ms == 20 and guard.ready([writer()], sim_ns=15*NS+20_000_000, now_ms=1100)
    assert not guard.clear(*point) and not guard.clear(*near)
    assert guard.position_fault(*near) == 'NAV2_POSITION_BLOCKED'
    assert guard.first_block['stamp_ns'] == 15*NS
    assert guard.first_block['lethal_cells' if value == 100 else 'unknown_cells'] > 0
    digest = guard.evidence['costmap_sha256']
    assert guard.clear(*m.station) and guard.clear(*opposite)
    assert not guard.clear(*m.pixel_to_world((70, 37)))  # static terrain
    assert not guard.clear(float('nan'), 0.) and not guard.clear(-1e7, 0.)
    msg.data[(100 - 60)*101 + 82] = 0
    assert not guard.clear(*point)  # changing the source buffer cannot reopen a cell
    pixels[60, 82] = 0
    assert guard.receive(grid(pixels, 16), [writer()], sim_ns=16*NS, now_ms=2100)
    assert guard.clear(*point) and guard.clear(*near)
    assert guard.first_block['costmap_sha256'] == digest != guard.evidence['costmap_sha256']


def test_inscribed_cost_is_checked_once(live):
    guard, pixels = live
    pixels[60, 82] = 99
    assert guard.receive(grid(pixels, 15), [writer()], sim_ns=15*NS, now_ms=1100)
    assert not guard.clear(*guard.campus.pixel_to_world((82, 60)))
    assert guard.clear(*guard.campus.pixel_to_world((76, 60)))


def test_stalled_caller_cannot_reuse_a_position_approval(terrain_case, monkeypatch):
    campus, pixels, _ = terrain_case
    guard = CampusGuard(campus)
    monkeypatch.setattr('hn_patrol.campus_guard._ms', lambda: 1000)
    assert guard.receive(grid(pixels), [writer()], sim_ns=14*NS)
    monkeypatch.setattr('hn_patrol.campus_guard._ms', lambda: 3500)
    assert not guard.clear(*campus.station)
    assert guard.reason == 'NAV2_COSTMAP_STALE' and guard.age_ms == 2500


def test_local_terrain_when_available():
    """Use real layer pixels and a generated cost array, without a Nav2 publisher."""
    from pathlib import Path
    from PIL import Image

    root = Path(os.getenv('HN_DATA_DIR', Path.home() / 'hypernova-data'))
    base = root / 'nav2_v3'
    terrain = root / 'pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml'
    if not base.is_dir() or not terrain.is_file():
        pytest.skip('optional campus data is not installed')
    campus = CampusMap.load(base, sim_nogo_yaml=terrain)
    guard = CampusGuard(campus)
    with Image.open(base / 'map.png') as image:
        blocked = np.asarray(image) != 254
    with Image.open(base / 'keepout_mask.png') as image:
        blocked |= np.asarray(image) == 0
    with Image.open(terrain.with_suffix('.pgm')) as image:
        nogo = np.asarray(image) == 0
    stamp = 14*NS + 123
    for layer, accepted in ((blocked | nogo, True), (blocked, False)):
        msg = costmap_message(layer.astype(np.int8) * 100, campus.origin)
        msg.header.stamp.sec = stamp // NS
        assert guard.receive(msg, [writer()], sim_ns=stamp) is accepted
        if accepted:
            assert guard.clear(*campus.station) and guard.evidence['sim_nogo_cells'] == int(nogo.sum())
        stamp += NS
    assert guard.latched and guard.reason == 'NAV2_SIM_NOGO_MISMATCH'


def physical_stop(world):
    """M1 can confirm rest while it correctly refuses to authorize walking."""
    d = world.driver
    age = time.monotonic_ns() // 1_000_000 - int(d.diag.get("assessed_steady_ms", "0"))
    return (0 <= age < 120 and d.diag.get("ODOM") == "CURRENT"
            and d.diag.get("stop_confirmed") == "true" and world.gait.still
            and not d.motion.active and not d.canceling and not d.goal)


def reject_resume(client, expected):
    try:
        client.command("resume")
    except ValueError as exc:
        assert str(exc) == expected, exc
        return str(exc)
    raise AssertionError(f"unexpected resume during {expected}")


def lethal_cells(guard, crossing):
    """Count marked cells within 40 cm in the actual ROS OccupancyGrid."""
    grid = guard.grid
    u, v = guard.campus.world_to_pixel(crossing.tolist())
    cost = np.asarray(grid.data, dtype=np.int8).reshape(grid.info.height, grid.info.width)[::-1]
    row, col = np.ogrid[-4:5, -4:5]  # v3 has 10 cm cells, north-up after the flip.
    return int(np.count_nonzero((cost[v-4:v+5, u-4:u+5] == 100) & (row**2 + col**2 <= 16)))


class Crossing:
    """Observe a real Nav2 map change, then request a fresh attempt on the same run."""

    def __init__(self):
        self.injected = self.held = self.stopped = self.clear = self.resumed = None
        self.initial_generation = self.rejected = None
        self.occupied_stamp = self.clear_stamp = None
        self.occupied_cells = 0
        self.min_gap = None

    def step(self, k, world, obs, sample):
        from sim_scenarios.moving_obstacle import BODY_RADIUS, RADIUS
        o, d, t = world.crossing, world.driver, world.steps / 50
        guard = world.campus_monitor.guard
        xy = world.x, world.y
        center = o.center(t)
        sample.update(authorized=world.authorized, lease_generation=world.lease_generation,
                      cylinder_xy=center or [0., 0.], cylinder_active=center is not None,
                      cylinder_hits=o.visible, crossing_blocked=o.blocked, scale=world.speed_scale)
        if center is not None:
            gap = math.dist(xy, center) - BODY_RADIUS - RADIUS
            self.min_gap = gap if self.min_gap is None else min(self.min_gap, gap)
            assert gap > 0., "crossing footprint overlap"
        if self.injected is None and math.dist(xy, d.patrol.map.station) > .65 and obs.speed > .2:
            assert guard.clear(*o.crossing.tolist()), "crossing already blocked"
            o.start(t)
            self.injected, self.initial_generation = k, world.lease_generation
        if o.blocked and guard.evidence and guard.evidence["stamp_ns"] / 1e9 >= o.blocked_s:
            count = lethal_cells(guard, o.crossing)
            if count > self.occupied_cells:
                self.occupied_stamp = guard.evidence["stamp_ns"]
                self.occupied_cells = count

    def finish(self, world):
        return dict(injection_step=self.injected, resume_rejected=self.rejected, crossing=dict(
            **world.crossing.snapshot(world.steps / 50), min_gap_50hz_m=self.min_gap,
            held_step=self.held, stopped_step=self.stopped, clear_step=self.clear,
            resumed_step=self.resumed, initial_generation=self.initial_generation,
            occupied_stamp_ns=self.occupied_stamp, peak_lethal_cells=self.occupied_cells,
            clear_stamp_ns=self.clear_stamp))


def verify_crossing(r, arrays, report):
    c = r["crossing"]
    start, stop, clear, resume = (c[k] for k in ("held_step", "stopped_step", "clear_step", "resumed_step"))
    assert r["resume_rejected"] == "MOVING_OBSTACLE"
    assert r["injection_step"] < start < stop <= clear < resume and resume - clear >= 25
    assert c["first_seen_s"] <= c["slowed_s"] < c["blocked_s"] < c["cleared_s"]
    assert c["peak_lethal_cells"] > 0 and c["occupied_stamp_ns"] < c["clear_stamp_ns"]
    assert c["clear_stamp_ns"] / 1e9 >= c["cleared_s"]
    assert arrays["joint_dwell"][stop] and arrays["stopped"][stop]
    assert arrays["joint_dwell"][resume] and arrays["stopped"][resume]
    assert c["min_gap_50hz_m"] > 0 and c["max_visible"] > 0
    assert np.any((arrays["scale"] == .7) & (arrays["command"][:, 0] > 0))
    moving = arrays["policy_input"].any(axis=1)
    assert np.allclose(arrays["authorized"][moving] * arrays["scale"][moving, None],
                       arrays["policy_input"][moving])
    assert not arrays["policy_input"][start+1:resume+1].any()
    assert not arrays["command"][start+1:resume+1].any()
    assert not arrays["authorized"][stop:resume+1].any()
    assert report["run"]["attempt"] == 2 and all(v["attempt"] == 2 for v in report["visits"])
    generations = arrays["lease_generation"]
    restart = np.flatnonzero(moving & (np.arange(len(moving)) > resume))
    assert len(restart), "no motion after explicit resume"
    first = restart[0]
    assert c["initial_generation"] > 0
    assert (generations[:start][moving[:start]] == c["initial_generation"]).all()
    assert generations[first] > c["initial_generation"]
    c["resumed_generation"] = int(generations[first])
    c["first_motion_step"] = int(first)
    assert any(e["kind"] == "REACTIVATED" for e in report["events"])


STALE = "NAV2_COSTMAP_STALE"
BLOCKED = "MOVING_OBSTACLE"
ACTIONS = ("arm", "resume", "return")
DWELL = 25  # Observe another half second after the last operator request.


class Compound(Crossing):
    """Use the same scan, veto and cancellation path as Crossing, without rearming."""

    def __init__(self):
        super().__init__()
        self.stale = self.probed = self.done = None
        self.denied = {}

    def step(self, k, world, obs, sample):
        super().step(k, world, obs, sample)
        m, d = world.campus_monitor, world.driver
        if self.held is not None:
            assert d.patrol.state["phase"] == "HELD" and world.crossing_pending
            assert not any(sample["policy_input"]) and not any(sample["command"]), "motion during hold"
            assert sample["generation"] == world.lease_generation == self.initial_generation
        sample.update(grid_sim_ns=world.steps * 20_000_000, grid_latched=m.guard.latched,
                      grid_frozen=m.inputs.freeze.exists(), grid_accepted=m.received,
                      grid_delivered_ns=m.last_received_stamp_ns, authority_active=d.motion.active,
                      crossing_pending=world.crossing_pending,
                      local_clear=world.crossing.can_resume(world.steps / 50, obs.still))

    def wait(self, k, world, client, stopped):
        d, m, o = world.driver, world.campus_monitor, world.crossing
        s, guard = d.patrol.state, m.guard
        assert s["phase"] == s["queue_state"] == "HELD" and s["reason"] == BLOCKED
        assert world.crossing_pending and not s["goal"]
        if self.held is None:
            assert self.injected is not None and o.blocked and guard.reason == "READY"
            self.held = k
            self.rejected = reject_resume(client, BLOCKED)
            self.accepted, self.last_stamp = m.received, m.last_received_stamp_ns
            self.run, self.version = s["run_id"], s["queue_version"]
            m.inputs.freeze.touch(exist_ok=False)
            return False
        assert k - self.held <= 600, "missing overlap, stop, scan clearance or post-clear grid delivery"
        assert (s["run_id"], s["queue_version"]) == (self.run, self.version)
        assert m.received == self.accepted and d.actions == 1
        if stopped and self.stopped is None:
            self.stopped = k
        if self.stale is None:
            assert o.blocked and m.last_received_stamp_ns == self.last_stamp
            if not guard.latched:
                return False
            assert guard.reason == STALE and guard.age_ms >= MAX_AGE_MS
            self.stale = k
            m.inputs.freeze.unlink()
            return False

        # The callback must run again. A new *delivered* grid is deliberately
        # not an admitted one: a stale CampusGuard needs a fresh startup.
        assert guard.latched and guard.reason == STALE and guard.grid is None
        if not o.can_resume(world.steps / 50, stopped):
            assert self.clear is None, "lost measured stop or fresh local clearance"
            return False
        if self.clear is None:
            self.clear = k
        assert d.canceled == 1 and not world.crossing_clear(stopped)
        if self.probed is None:
            stamp = m.last_received_stamp_ns
            if stamp < round(o.cleared_s * 1e9):
                return False
            assert 0 <= world.steps * 20_000_000 - stamp < MAX_AGE_MS * 1_000_000
            self.probed, self.delivery = k, stamp
            client.beat()
            for action in ACTIONS:
                try:
                    client.command(action, run_id=self.run, expected_queue_version=self.version)
                except ValueError as exc:
                    assert str(exc) == STALE, (action, exc)
                    self.denied[action] = str(exc)
                else:
                    raise AssertionError(f"{action} accepted with a stale costmap")
        if k - self.probed < DWELL:
            return False
        self.done = k
        return True

    def finish(self, world):
        assert self.done is not None and physical_stop(world)
        extra = super().finish(world)
        extra.update(held_step=self.held, compound=dict(
            freeze_step=self.held, stale_step=self.stale, restore_step=self.stale,
            last_accepted_stamp_ns=self.last_stamp, accepted_before_freeze=self.accepted,
            post_clear_delivery_ns=self.delivery, probe_step=self.probed,
            rejected=self.denied, verified_step=self.done))
        return extra


def verify_compound(result, arrays, report):
    """Check the persisted trace independently of the live wait loop."""
    c, proof, a = result["crossing"], result["compound"], arrays
    held, stop, clear = c["held_step"], c["stopped_step"], c["clear_step"]
    stale, probe, end = (proof[key] for key in ("stale_step", "probe_step", "verified_step"))
    assert result["injection_step"] < held < stale == proof["restore_step"] < clear <= probe
    assert held == proof["freeze_step"] == result["held_step"] and held < stop <= clear
    assert end == len(a["command"]) - 1 and end - probe >= DWELL
    assert c["first_seen_s"] <= c["slowed_s"] < c["blocked_s"] < c["cleared_s"]
    assert c["max_visible"] > 0 and c["min_gap_50hz_m"] > 0 and c["resumed_step"] is None
    assert a["crossing_blocked"][held:stale+1].all() and a["cylinder_hits"][held] > 0
    assert a["local_clear"][clear:].all() and not a["crossing_blocked"][clear:].any()
    assert a["crossing_pending"][held:].all()
    assert np.any((a["scale"][:held] == .7) & (a["command"][:held, 0] > 0))
    assert np.allclose(a["policy_input"], a["authorized"] * a["scale"][:, None])
    assert not a["policy_input"][held+1:].any() and not a["command"][held+1:].any()
    assert not a["authorized"][stop:].any() and not a["authority_active"][stop:].any()
    assert a["stopped"][stop:].all() and a["joint_dwell"][stop:].all()
    for key in ("generation", "lease_generation"):
        assert c["initial_generation"] > 0 and (a[key][held:] == c["initial_generation"]).all()

    grid = result["campus"]
    assert grid["latched"] and not grid["ready"] and grid["reason"] == STALE
    assert not a["grid_latched"][:stale].any() and a["grid_latched"][stale:].all()
    assert a["grid_age_ms"][stale] >= MAX_AGE_MS
    assert a["grid_frozen"][held+1:stale+1].all() and not a["grid_frozen"][stale+1:].any()
    assert (a["grid_accepted"][held:] == proof["accepted_before_freeze"]).all()
    assert grid["received"] == proof["accepted_before_freeze"] > 0
    assert (a["grid_delivered_ns"][held:stale+1] == proof["last_accepted_stamp_ns"]).all()
    stamp = proof["post_clear_delivery_ns"]
    assert proof["last_accepted_stamp_ns"] > 0 and stamp == a["grid_delivered_ns"][probe]
    assert a["grid_sim_ns"][stale] < round(c["cleared_s"] * 1e9) <= stamp
    assert 0 <= a["grid_sim_ns"][probe] - stamp < MAX_AGE_MS * 1_000_000
    assert result["resume_rejected"] == result["last_reason"] == BLOCKED
    assert proof["rejected"] == dict.fromkeys(ACTIONS, STALE)
    assert result["measured_stop"] and result["nav_actions"] == result["canceled"] == 1
    assert result["events"] == ["acquire", "FollowPath", "revoke", "canceled"]
    assert report["run"]["attempt"] == 1 and report["run"]["status"] == "HELD" and not report["visits"]
    assert not any(e["kind"] == "REACTIVATED" for e in report["events"])


def test_physical_rest_is_independent_of_permission_but_needs_fresh_feedback():
    health = dict(assessed_steady_ms=str(time.monotonic_ns() // 1_000_000), ODOM="CURRENT",
                  stop_confirmed="true", reason="HELD", auto_eligible="false")
    d = Obj(diag=health, motion=Obj(active=False), canceling=False, goal=None)
    world = Obj(driver=d, gait=Obj(still=True))
    assert physical_stop(world)
    for obj, attr, value in [(d.motion, "active", True), (d, "canceling", True),
                             (d, "goal", {"id": "pending"}), (world.gait, "still", False)]:
        original = getattr(obj, attr)
        setattr(obj, attr, value)
        assert not physical_stop(world)
        setattr(obj, attr, original)
    for key, value in [("ODOM", "STALE"), ("stop_confirmed", "false"), ("assessed_steady_ms", "0")]:
        d.diag = dict(health, **{key: value})
        assert not physical_stop(world)


def test_only_marked_cells_on_the_correct_side_of_the_grid_count():
    data = np.zeros((32, 32), dtype=np.int8)
    data[-7, 8:12] = [-1, 99, 100, 100]
    data[6, 8] = data[-7, 13] = 100  # opposite row and 50 cm away
    guard = Obj(grid=Obj(data=data.ravel(), info=Obj(height=32, width=32)),
                campus=Obj(world_to_pixel=lambda point: (8, 6)))
    assert lethal_cells(guard, np.array([1., 2.])) == 2
    data[-7, 10:12] = 0
    assert not lethal_cells(guard, np.array([1., 2.]))


@pytest.fixture
def crossing():
    n = 41
    r = dict(resume_rejected="MOVING_OBSTACLE", injection_step=0,
             crossing=dict(held_step=5, stopped_step=7, clear_step=10, resumed_step=35,
                           first_seen_s=.01, slowed_s=.02, blocked_s=.1, cleared_s=.2,
                           occupied_stamp_ns=150_000_000, clear_stamp_ns=200_000_000, peak_lethal_cells=1,
                           min_gap_50hz_m=.95, max_visible=50, initial_generation=1))
    a = dict(authorized=np.zeros((n, 3)), scale=np.ones(n), lease_generation=np.ones(n, int),
             joint_dwell=np.ones(n, bool), stopped=np.ones(n, bool))
    a["authorized"][[2, 36, 40], 0] = .45
    a["scale"][2] = .7
    a["lease_generation"][36:] = 2
    a["lease_generation"][40] = 3
    a["policy_input"] = a["authorized"] * a["scale"][:, None]
    a["command"] = a["policy_input"].copy()
    report = dict(run=dict(attempt=2), visits=[dict(attempt=2)], events=[dict(kind="REACTIVATED")])
    return r, a, report


def test_resumed_generation_is_from_the_first_moving_sample(crossing):
    result, arrays, report = crossing
    verify_crossing(result, arrays, report)
    assert result["crossing"]["resumed_generation"] == 2
    assert result["crossing"]["first_motion_step"] == 36


@pytest.mark.parametrize("column,index,value", [
    ("lease_generation", 36, 1), ("scale", 2, 1.), ("command", 9, .1),
    ("authorized", 8, .2), ("policy_input", 10, .2), ("joint_dwell", 35, False), ("stopped", 7, False)])
def test_reject_early_motion_or_mismatched_authority(crossing, column, index, value):
    result, arrays, report = crossing
    arrays[column][index] = value
    with pytest.raises(AssertionError):
        verify_crossing(result, arrays, report)


@pytest.mark.parametrize("field,value", [("peak_lethal_cells", 0), ("clear_stamp_ns", 199_999_999),
                                         ("occupied_stamp_ns", 200_000_000)])
def test_reject_unproven_grid_transition(crossing, field, value):
    result, arrays, report = crossing
    result["crossing"][field] = value
    with pytest.raises(AssertionError):
        verify_crossing(result, arrays, report)


@pytest.fixture
def trial(tmp_path, terrain_case):
    campus, pixels, _ = terrain_case
    o, lidar = MovingObstacle(campus.station), FlatScanner()
    rot = attitude(math.atan2(1., 4.9))
    s = dict(phase="HELD", queue_state="HELD", reason=BLOCKED, goal=None, run_id="sim", queue_version=2)
    d = Obj(motion=Obj(active=True), actions=1, canceled=0, goal=None, canceling=False,
            patrol=Obj(state=s, map=campus))
    # Bypass ROS subscription creation only. Use the real freeze check and guard.
    m = CampusMonitor.__new__(CampusMonitor)
    m.inputs = Obj(freeze=tmp_path / "freeze_costmap")
    m.guard, m.received, m.last_received_stamp_ns = CampusGuard(campus), 0, 0
    m._writers = lambda: [writer()]
    w = m.world = Obj(driver=d, gait=Obj(still=False), campus_monitor=m, crossing=o, lease_generation=1,
                      crossing_pending=False, crossing_clear=lambda stopped: m.status()["ready"])
    actions = []

    def command(action, **params):
        actions.append(action)
        if o.blocked:
            assert action == "resume"
            raise ValueError(BLOCKED)
        assert params == dict(run_id="sim", expected_queue_version=2)
        assert o.can_resume(w.steps / 50, w.gait.still)
        raise ValueError(m.status()["reason"])

    client, scenario = Obj(beat=lambda: None, command=command), Compound()
    distance, trace = .66, []
    for k in range(500):
        w.steps = 700 + k
        w.x, w.y = np.array(campus.station) + o.forward * distance
        if k % 50 == 0:
            m.receive(grid(pixels, w.steps // 50))
        m.status()
        w.authorized = (.45 if d.motion.active else 0., 0., 0.)
        w.speed_scale = 0. if m.guard.latched else o.speed_scale
        velocity = np.asarray(w.authorized) * w.speed_scale
        distance += velocity[0] / 50
        pos = np.array([w.x, w.y, .3])
        if k * 2 // 5 != (k-1) * 2 // 5:
            o.scan(w.steps / 50, lidar, pos, rot, *lidar.scan(pos, rot))
        if o.blocked:
            w.crossing_pending, d.motion.active, d.canceled = True, False, 1
        stopped = w.gait.still = scenario.held is not None and k >= scenario.held + 10
        d.diag = dict(assessed_steady_ms=time.monotonic_ns() // 1_000_000, ODOM="CURRENT",
                      stop_confirmed="true" if stopped else "false")
        trace.append(dict(command=velocity, policy_input=velocity, generation=1, grid_age_ms=m.guard.age_ms,
                          stopped=stopped, joint_dwell=stopped))
        scenario.step(k, w, Obj(still=stopped, speed=velocity[0]), trace[-1])
        if w.crossing_pending and scenario.wait(k, w, client, stopped):
            break
    extra = scenario.finish(w)
    assert actions == ["resume", *ACTIONS] and not m.inputs.freeze.exists()
    result = dict(**extra, last_reason=BLOCKED, campus=m.status(), measured_stop=stopped, nav_actions=1,
                  canceled=1, events=["acquire", "FollowPath", "revoke", "canceled"])
    report = dict(run=dict(attempt=1, status="HELD"), visits=[], events=[])
    return result, {key: np.asarray([row[key] for row in trace]) for key in trace[0]}, report


def test_post_clear_delivery_does_not_readmit_the_grid(trial):
    result, arrays, report = trial
    verify_compound(result, arrays, report)
    json.dumps(result, allow_nan=False)
    proof = result["compound"]
    assert arrays["grid_delivered_ns"][-1] > proof["last_accepted_stamp_ns"]
    assert result["campus"]["received"] == proof["accepted_before_freeze"]


@pytest.mark.parametrize("key,value", [
    ("authorized", .1), ("authority_active", True), ("generation", 2), ("lease_generation", 2),
    ("command", .1), ("joint_dwell", False), ("stopped", False), ("crossing_pending", False),
    ("local_clear", False), ("grid_latched", False), ("grid_accepted", 99)])
def test_reject_transient_reactivation_or_missing_stop(trial, key, value):
    result, arrays, report = trial
    arrays[key][-5] = value
    with pytest.raises(AssertionError):
        verify_compound(result, arrays, report)


@pytest.mark.parametrize("defect", ["late_stale", "old_delivery", "wrong_denial", "new_attempt", "new_goal"])
def test_reject_unproven_overlap_or_recovery(trial, defect):
    result, arrays, report = trial
    proof = result["compound"]
    if defect == "late_stale":
        arrays["crossing_blocked"][proof["stale_step"]] = False
    elif defect == "old_delivery":
        arrays["grid_delivered_ns"][proof["probe_step"]] = proof["post_clear_delivery_ns"] = (
            proof["last_accepted_stamp_ns"])
    elif defect == "wrong_denial":
        proof["rejected"]["return"] = "RUN_ID_REQUIRED"
    elif defect == "new_attempt":
        report["run"]["attempt"] += 1
    else:
        result["events"].append("acquire")
    with pytest.raises(AssertionError):
        verify_compound(result, arrays, report)
