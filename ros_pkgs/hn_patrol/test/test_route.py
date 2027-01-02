# SPDX-License-Identifier: Apache-2.0
"""Route geometry and content binding. No running ROS graph is required."""

from array import array
from contextlib import closing
import copy
import io
import json
import math
from shutil import copyfile
from types import SimpleNamespace

import numpy as np
from PIL import Image
import pytest
import yaml

from hn_patrol.engine import Observation, Patrol
from hn_patrol.route import CampusMap


def layer(directory, name, grid, **changes):
    meta = dict(image=name + '.png', resolution=.1, mode='trinary', negate=0,
                origin=[-53.51, 114.56, 0.], occupied_thresh=.65, free_thresh=.1)
    meta.update(changes)
    (directory / (name + '.yaml')).write_text(yaml.safe_dump(meta))
    Image.fromarray(grid).save(directory / (name + '.png'))


@pytest.fixture
def bundle(tmp_path):
    grid = np.full((101, 101), 254, np.uint8)
    grid[75, 50] = 205  # Unknown in the static map.
    layer(tmp_path, 'map', grid)
    grid.fill(254)
    grid[25, 50] = 0  # Known clear in the static map, outside the road.
    layer(tmp_path, 'keepout_mask', grid)
    return tmp_path


def test_ros_cell_coordinates_and_inflation(bundle):
    campus = CampusMap.load(bundle)
    x, y = campus.station
    assert campus.world_to_pixel([x, y]) == (50, 50)
    assert campus.world_to_pixel([x, y + 2.5]) == (50, 25)
    assert campus.pixel_to_world((50, 75)) == pytest.approx([x, y - 2.5])
    assert not campus.free(x, y + 2.5) and not campus.free(x, y - 2.5)
    assert not campus.free(x, y + 2.)  # The centre alone fits.
    assert not campus.free(x + 4.8, y)  # Body extends off the map.
    assert not campus.free(x - 10., y)
    assert not campus.free(x, math.nan)
    assert Image.open(io.BytesIO(campus.png())).size == (101, 101)
    assert json.loads(json.dumps(campus.metadata()))['station'] == campus.station


@pytest.mark.parametrize('name', ['map.yaml', 'map.png', 'keepout_mask.yaml', 'keepout_mask.png'])
def test_missing_bundle_files_are_rejected(bundle, name):
    (bundle / name).unlink()
    with pytest.raises(ValueError):
        CampusMap.load(bundle)


@pytest.mark.parametrize('change', [
    dict(origin=[-53.5, 114.56, 0.]), dict(negate=1), dict(resolution=.2),
    dict(frame_id='odom'), dict(image='../map.png'), dict(free_thresh=.25),
])
def test_malformed_or_misaligned_layers_are_rejected(bundle, change):
    layer(bundle, 'keepout_mask', np.full((101, 101), 254, np.uint8), **change)
    with pytest.raises(ValueError):
        CampusMap.load(bundle)


def test_grid_size_and_polarity(bundle):
    layer(bundle, 'keepout_mask', np.full((102, 101), 254, np.uint8))
    with pytest.raises(ValueError):
        CampusMap.load(bundle)
    layer(bundle, 'keepout_mask', np.zeros((101, 101), np.uint8))
    with pytest.raises(ValueError, match='station'):
        CampusMap.load(bundle)


def test_every_layer_affects_version_and_sim_nogo_can_disconnect_the_road(bundle):
    campus = CampusMap.load(bundle)
    x, y = campus.station
    target = [x + 3, y]
    proposal = campus.route([target])
    token = campus.approval(proposal)
    assert CampusMap.load(bundle).verify(proposal, token)
    for name in ('map', 'keepout_mask'):
        before = CampusMap.load(bundle).version
        path = bundle / (name + '.yaml')
        path.write_text(path.read_text() + '\n')
        assert CampusMap.load(bundle).version != before
        before = CampusMap.load(bundle).version
        path = bundle / (name + '.png')
        with Image.open(path) as image:
            image.putpixel((0, 0), 0)
            image.save(path)
        assert CampusMap.load(bundle).version != before
    assert not CampusMap.load(bundle).verify(proposal, token)
    grid = np.full((101, 101), 254, np.uint8)
    grid[:, 65] = 0
    layer(bundle, 'sim_nogo', grid)
    restricted = CampusMap.load(bundle)
    assert restricted.sim_nogo and restricted.free(*target)
    with pytest.raises(ValueError, match='no safe route'):
        restricted.plan([x, y], target)
    (bundle / 'sim_nogo.yaml').unlink()
    with pytest.raises(ValueError):
        CampusMap.load(bundle)


def test_local_repair_preserves_safe_vertices_heading_passpoint_and_return():
    campus = CampusMap.synthetic()
    drawn = [[2, 0], [2.5, 0], [4, 0], [5.5, 0], [6, 0]]
    points = [dict(x=2, y=0, required=False),
              dict(x=6, y=0, yaw=math.pi, inspect=True, original=drawn)]
    first, second, home = campus.route(points, dict(x=0, y=2, yaw=-1.0))
    assert not first['required'] and not first['corrected']
    assert second['required'] and second['inspect'] and second['yaw'] == math.pi
    assert second['original'] == drawn and second['corrected'] and second['correction_reason']
    assert second['path'][:2] == drawn[:2] and second['path'][-2:] == drawn[-2:]
    assert [4, 0] not in second['path']
    assert home['name'] == 'HOME' and not home['inspect'] and home['required']
    assert home['yaw'] == -1 and home['path'][-1] == [0, 2]
    assert campus.approval([first, second, home])
    with pytest.raises(ValueError, match='W2'):
        campus.route([points[0], dict(x=4, y=0, required=True)])
    with pytest.raises(ValueError, match='HOME'):
        campus.route([points[0]], [4, 0])


def test_approval_covers_order_geometry_requirements_and_home():
    campus = CampusMap.synthetic()
    approved = campus.route(campus.demo_points()[1])
    token = campus.approval(approved)
    assert campus.verify(json.loads(json.dumps(approved)), token)
    assert not campus.verify(approved[1:], token)
    assert not campus.verify(approved[:-1], token)
    for field, value in [('required', False), ('yaw', 1.), ('inspect', False),
                         ('original', []), ('map_version', 'old'), ('path', [[2, 0], [6, 0]])]:
        mutated = copy.deepcopy(approved)
        mutated[1][field] = value
        assert not campus.verify(mutated, token)
    # Modifying a proposal must not poison the cached planner result.
    approved[1]['path'][1][1] = -100.
    assert campus.verify(campus.route(campus.demo_points()[1]), token)


def test_rejoin_respects_active_leg_and_cannot_widen_approved_corridor():
    campus = CampusMap.synthetic()
    first, second, _ = campus.route([[2, 0], [2, 3]])
    assert campus.rejoin([1, .5], first) == [[1, .5], [1, 0], [2, 0]]
    assert campus.in_corridor([2, 1], second)
    assert not campus.in_corridor([2, 1], first)
    assert not campus.in_corridor([1, .501], first)
    assert not campus.in_corridor([1, 0], dict(first, map_version='old'))
    with pytest.raises(ValueError):
        campus.rejoin([1, .501], first, corridor=100)
    with pytest.raises(ValueError):
        campus.rejoin([2, 0], dict(first, path=[[2, 0], [6, 0]]))
    assert campus.rejoin([2, 0], dict(first, path=[[2, 0]])) == [[2, 0]]


def test_earlier_traversal_wins_at_a_crossing():
    campus = CampusMap.synthetic()
    drawn = [[0, 0], [2, 2], [0, 2], [2, 0]]
    segment = campus.route([dict(x=2, y=0, original=drawn)])[0]
    assert segment['path'] == drawn
    assert campus.rejoin([1, 1], segment) == [[1, 1], [2, 2], [0, 2], [2, 0]]
    assert campus.rejoin([1.1, .9], segment)[-3:] == [[2, 2], [0, 2], [2, 0]]


def test_touching_an_inflated_corner_is_not_a_free_shortcut():
    campus = CampusMap.synthetic()
    a, b = [3.13, .93], [3.17, .97]
    assert campus.free(*a) and campus.free(*b)
    assert not campus.free(3.15, .95)
    path = campus.plan(a, b)
    assert len(path) > 2
    assert not campus.in_corridor(a, dict(map_version=campus.version, path=[a, b]))
    for p, q in zip(path, path[1:]):
        midpoint = [(x + y) / 2 for x, y in zip(p, q)]
        assert campus.in_corridor(midpoint, dict(map_version=campus.version, path=path))


@pytest.mark.parametrize('point', [
    [True, 0.], [math.inf, 0.], dict(x=1, y=0, yaw=math.nan),
    dict(x=1, y=0, inspect=True, required=False), dict(x=1, y=0, radius=-.1),
    dict(x=1, y=0, name='HOME'), dict(x=1, y=0, original=[[1e6, 0]]),
])
def test_invalid_waypoint_is_never_silently_accepted(point):
    with pytest.raises(ValueError):
        CampusMap.synthetic().route([point])


def test_v3_demo_when_local_data_is_available(nav2_v3):
    campus = CampusMap.load(nav2_v3)
    assert campus.world_to_pixel(campus.station) == (340, 1054)
    short, long = [campus.route(points) for points in campus.demo_points()]
    assert campus.approval(short) and campus.approval(long)
    assert long[1]['path'][-1] == [21.9, 184.4]
    assert long[1]['corrected'] and long[-1]['path'][-1] == campus.station


def terrain_layer(directory, grid, origin=(-53.51, 114.56, 0.), ext='pgm'):
    """Mirror the P5 output of 44c6847 tools/map/sim_nogo_mask.py."""
    directory.mkdir(exist_ok=True)
    path = directory / 'sim_nogo.yaml'
    path.write_text(yaml.safe_dump(dict(image='sim_nogo.' + ext, mode='trinary',
                                        resolution=.1, origin=list(origin), negate=0,
                                        occupied_thresh=.65, free_thresh=.1)))
    Image.fromarray(grid).save(directory / ('sim_nogo.' + ext))
    return path


@pytest.mark.parametrize("gap", [19, 33])
def test_terrain_detours_prefer_turn_clearance_but_allow_safe_narrow_roads(bundle, gap):
    terrain = np.full((101, 101), 205, np.uint8)
    terrain[gap:, 68] = 0
    campus = CampusMap.load(bundle, sim_nogo_yaml=terrain_layer(bundle / 'terrain', terrain))
    a, b = campus.station, campus.pixel_to_world((87, 50))
    assert not campus._clear(a, b)
    path = campus.plan(a, b)
    assert path[0] == a and path[-1] == b
    assert all(campus._clear(p, q) for p, q in zip(path, path[1:]))
    assert all(campus._clear(p, q, campus._preferred)
               for p, q in zip(path, path[1:])) == (gap == 33)


def test_turning_stop_zone_is_included_in_static_wall_detours(bundle):
    # The straight centreline clears the body, but a turn next to the wall
    # would put the same wall inside the rectangular stop zone.
    grid = np.full((101, 101), 254, np.uint8)
    grid[40, 68] = 0
    layer(bundle, "map", grid)
    terrain = terrain_layer(bundle / "terrain", np.full_like(grid, 205))
    campus = CampusMap.load(bundle, sim_nogo_yaml=terrain)
    a, b = campus.station, campus.pixel_to_world((87, 50))
    assert campus._clear(a, b) and not campus._clear(a, b, campus._guard_clear)
    path = campus.plan(a, b)
    assert len(path) > 2 and path[0] == a and path[-1] == b
    assert all(campus._clear(p, q, campus._guard_clear) for p, q in zip(path, path[1:]))
    assert campus.plan(a, b) == path


def costmap_message(pixels, origin=(-53.51, 114.56, 0.)):
    """A ROS OccupancyGrid-shaped test input in southwest-first order."""
    ns = SimpleNamespace
    pose = ns(position=ns(x=origin[0], y=origin[1], z=0.), orientation=ns(x=0., y=0., z=0., w=1.))
    return ns(header=ns(frame_id='pair360_map', stamp=ns(sec=14, nanosec=123)),
              info=ns(width=pixels.shape[1], height=pixels.shape[0], resolution=float(np.float32(.1)),
                      origin=pose), data=array('b', pixels[::-1].astype(np.int8).tobytes()))


@pytest.fixture
def terrain_case(bundle):
    terrain = np.full((101, 101), 205, np.uint8)
    terrain[37, 70] = 0
    path = terrain_layer(bundle / 'derived', terrain)
    campus = CampusMap.load(bundle, sim_nogo_yaml=path)
    pixels = np.zeros_like(terrain, dtype=np.int8)
    pixels[75, 50] = -1  # static unknown
    pixels[25, 50] = 100  # keepout
    pixels[37, 70] = 100  # terrain, on a formerly traversable road
    return campus, pixels, path


@pytest.mark.parametrize('ext', ['pgm', 'png'])
def test_terrain_205_preserves_both_free_and_excluded_cells(bundle, ext):
    base = CampusMap.load(bundle)
    terrain = np.full((101, 101), 205, np.uint8)
    terrain[37, 70] = 0
    terrain_layer(bundle, terrain, ext=ext)
    campus = CampusMap.load(bundle)
    assert campus.sim_nogo and campus.free(*campus.station)
    assert base.free(*base.pixel_to_world((70, 37)))
    for pixel in ((70, 37), (50, 25), (50, 75)):
        assert not campus.free(*campus.pixel_to_world(pixel))
    assert campus.free(*campus.pixel_to_world((70, 63)))  # no vertical inversion


def test_terrain_hash_binds_the_approval_to_both_files(bundle, terrain_case):
    campus, _, path = terrain_case
    route = campus.route([[campus.station[0] + 1, campus.station[1]]])
    token = campus.approval(route)
    path.write_text(path.read_text() + '# another terrain source\n')
    same_cells = CampusMap.load(bundle, sim_nogo_yaml=path)
    assert campus.version != same_cells.version and not same_cells.verify(route, token)
    pgm = path.with_suffix('.pgm')
    with Image.open(pgm) as image:
        image.putpixel((3, 4), 0)
        image.save(pgm)
    changed = CampusMap.load(bundle, sim_nogo_yaml=path)
    assert changed.version != same_cells.version and not changed.verify(route, token)
    pgm.unlink()
    with pytest.raises(ValueError):
        CampusMap.load(bundle, sim_nogo_yaml=path)


@pytest.mark.parametrize('fault', ['size', 'origin', 'image_path', 'cell', 'wrong_format'])
def test_simulator_overlay_rejects_unaligned_and_ambiguous_inputs(bundle, fault):
    grid = np.full((101, 102 if fault == 'size' else 101), 205, np.uint8)
    if fault == 'cell':
        grid[1, 1] = 254  # not a value produced by the PGM generator
    path = terrain_layer(bundle / 'derived', grid)
    if fault == 'origin':
        path.write_text(path.read_text().replace('-53.51', '-53.50'))
    elif fault == 'image_path':
        path.write_text(path.read_text().replace('sim_nogo.pgm', '../sim_nogo.pgm'))
    elif fault == 'wrong_format':
        Image.fromarray(grid).save(path.with_suffix('.pgm'), format='PNG')
    with pytest.raises(ValueError):
        CampusMap.load(bundle, sim_nogo_yaml=path)


def test_campus_sim_needs_a_fresh_check_before_queue_recovery(bundle, terrain_case):
    base = CampusMap.load(bundle)
    campus, pixels, _ = terrain_case
    db = bundle / 'campus.db'
    msg = costmap_message(pixels)
    with closing(Patrol(':memory:', base)) as mock:
        assert mock.nav2_check is None
    with closing(Patrol(':memory:', CampusMap.synthetic(), mode='SIM')) as synthetic:
        assert synthetic.nav2_check is None
    with pytest.raises(ValueError, match='SIM_NOGO_REQUIRED'):
        Patrol(db, base, mode='SIM', nav2_costmap=msg)
    with pytest.raises(ValueError, match='NAV2_COSTMAP_REQUIRED'):
        Patrol(db, campus, mode='SIM')
    assert not db.exists()
    with closing(Patrol(db, campus, mode='SIM', nav2_costmap=msg)) as patrol:
        evidence = patrol.nav2_check
        assert evidence['map_version'] == campus.version
        assert evidence['keepout_cells'] == evidence['sim_nogo_cells'] == 1
        assert evidence['sim_nogo_road_cells'] == 1
        assert evidence['stamp_ns'] == 14_000_000_123 and evidence['free_safe_cells'] > 0
        assert len(evidence['costmap_sha256']) == 64
        x, y = campus.station
        route = patrol.command('save', 'save', name='one', points=[dict(name='W1', x=x + 1, y=y)])
        patrol.command('approve', 'approve', **route)
        patrol.command('queue', 'enqueue', route_id=route['route_id'])
        patrol.command('arm', 'arm')
        assert patrol.tick(Observation(x, y))['name'] == 'W1'
    for replay in (True, evidence, None):
        with pytest.raises(ValueError, match='NAV2_COSTMAP'):
            Patrol(db, campus, mode='SIM', nav2_costmap=replay)
    msg.data[(100 - 37) * 101 + 70] = 0
    with pytest.raises(ValueError, match='NAV2_SIM_NOGO_MISMATCH'):
        Patrol(db, campus, mode='SIM', nav2_costmap=msg)


@pytest.mark.parametrize('missing', ['keepout', 'terrain', 'terrain_over_keepout'])
def test_each_campus_restriction_needs_observable_cells(bundle, terrain_case, missing):
    _, pixels, path = terrain_case
    if missing == 'keepout':
        layer(bundle, 'keepout_mask', np.full((101, 101), 254, np.uint8))
    else:
        terrain = np.full((101, 101), 205, np.uint8)
        if missing == 'terrain_over_keepout':
            terrain[25, 50] = 0
        terrain_layer(path.parent, terrain)
    campus = CampusMap.load(bundle, sim_nogo_yaml=path)
    with pytest.raises(ValueError, match='NAV2_'):
        campus.check_nav2_costmap(costmap_message(pixels))


@pytest.mark.parametrize('fault', [
    'frame', 'origin', 'turn', 'size', 'resolution', 'time', 'length', 'value', 'float',
    'keepout', 'nogo', 'unknown', 'north_first', 'fully_blocked', 'fully_free',
])
def test_costmap_structure_and_active_layers_are_checked(terrain_case, fault):
    campus, pixels, _ = terrain_case
    if fault == 'keepout':
        pixels[25, 50] = 99
    elif fault == 'nogo':
        pixels[37, 70] = -1
    elif fault == 'unknown':
        pixels[75, 50] = 0
    elif fault == 'north_first':
        pixels = pixels[::-1]
    elif fault == 'fully_blocked':
        pixels.fill(100)
    elif fault == 'fully_free':
        pixels.fill(0)
    msg = costmap_message(pixels)
    if fault == 'frame':
        msg.header.frame_id = 'odom'
    elif fault == 'origin':
        msg.info.origin.position.y += .05
    elif fault == 'turn':
        msg.info.origin.orientation.z = .2
    elif fault == 'size':
        msg.info.width += 1
    elif fault == 'resolution':
        msg.info.resolution = .2
    elif fault == 'time':
        msg.header.stamp.sec = -1
    elif fault == 'length':
        msg.data.pop()
    elif fault == 'value':
        msg.data[-1] = 101
    elif fault == 'float':
        msg.data = np.array(msg.data, dtype=float)
    with pytest.raises(ValueError, match='NAV2_'):
        campus.check_nav2_costmap(msg)


def test_local_v3_sim_with_separate_synthetic_terrain_and_costmap(tmp_path, nav2_v3):
    directory = tmp_path / 'base'
    directory.mkdir()
    for name in ('map.yaml', 'map.png', 'keepout_mask.yaml', 'keepout_mask.png'):
        copyfile(nav2_v3 / name, directory / name)
    base = CampusMap.load(directory)
    with pytest.raises(ValueError, match='SIM_NOGO_REQUIRED'):
        Patrol(':memory:', base, mode='SIM')
    with Image.open(directory / 'map.png') as image:
        static = np.asarray(image)
    with Image.open(directory / 'keepout_mask.png') as image:
        keepout = np.asarray(image)
    terrain = np.full_like(static, 205)
    u, v = base.world_to_pixel([21.9, 184.4])
    assert base.free(21.9, 184.4)
    terrain[v, u] = 0
    path = terrain_layer(tmp_path, terrain, base.origin)
    campus = CampusMap.load(directory, sim_nogo_yaml=path)
    assert not campus.free(21.9, 184.4)
    pixels = np.where(static == 205, -1, 0).astype(np.int8)
    pixels[(static == 0) | (keepout == 0)] = 100
    with pytest.raises(ValueError, match='NAV2_SIM_NOGO_MISMATCH'):
        campus.check_nav2_costmap(costmap_message(pixels, base.origin))
    pixels[v, u] = 100
    with closing(Patrol(':memory:', campus, mode='SIM',
                        nav2_costmap=costmap_message(pixels, base.origin))) as p:
        assert p.nav2_check['keepout_cells'] == np.count_nonzero(keepout == 0)
        assert p.nav2_check['sim_nogo_cells'] == 1
