# SPDX-License-Identifier: Apache-2.0
"""Live cost updates, crossing events and combined campus hazards."""
import json
import math
import os
import time
from types import SimpleNamespace as Obj

import numpy as np
import pytest

from campus_challenges import lethal_cells, physical_stop, verify_crossing
from campus_runtime import CampusMonitor
from compound_trial import ACTIONS, BLOCKED, Compound, verify_compound
from hn_patrol.campus_guard import CampusGuard
from hn_patrol.route import CampusMap
from moving_obstacle import MovingObstacle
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
