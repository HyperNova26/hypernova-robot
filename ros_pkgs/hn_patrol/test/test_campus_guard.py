# SPDX-License-Identifier: Apache-2.0
"""Campus SIM admission and live cost updates, without a running ROS graph."""
import os
from types import SimpleNamespace

import pytest

from hn_patrol.campus_guard import CampusGuard
from hn_patrol.route import CampusMap
from test_route import bundle, costmap_message, terrain_case  # reuse the M7 grid fixtures


NS = 1_000_000_000


def writer(gid=1):
    return SimpleNamespace(node_name='global_costmap', node_namespace='/global_costmap',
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
    import numpy as np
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
