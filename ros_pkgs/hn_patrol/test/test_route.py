# SPDX-License-Identifier: Apache-2.0
"""Route geometry and content binding. No running ROS graph is required."""

import copy
import io
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image
import pytest
import yaml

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


def test_v3_demo_when_local_data_is_available():
    directory = Path.home() / 'hypernova-data' / 'nav2_v3'
    if not directory.is_dir():
        pytest.skip('optional PAIR360 v3 data bundle is not installed')
    campus = CampusMap.load(directory)
    assert campus.world_to_pixel(campus.station) == (340, 1054)
    short, long = [campus.route(points) for points in campus.demo_points()]
    assert campus.approval(short) and campus.approval(long)
    assert long[1]['path'][-1] == [21.9, 184.4]
    assert long[1]['corrected'] and long[-1]['path'][-1] == campus.station
