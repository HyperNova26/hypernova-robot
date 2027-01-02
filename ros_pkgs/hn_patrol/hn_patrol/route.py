# SPDX-License-Identifier: Apache-2.0
"""Static, single-robot MOCK/SIM route proposals in pair360_map (metres)."""

import hashlib
import heapq
import io
import json
import math
from pathlib import Path
import sys

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
import yaml


# hn_nav2_sim's rear corner is hypot(0.44, 0.21) m from trunk. The disk
# includes a simulation margin and covers all headings, including turns.
BODY_RADIUS = 0.55
# Body-frame half extents of the reversible patrol's measured stop zone.
STOP_FORWARD_M, STOP_SIDE_M = 1.05, .70
STOP_SWEEP_M = math.hypot(STOP_FORWARD_M, STOP_SIDE_M)
CORRIDOR = 0.50  # Maximum approved centre deviation, independently of obstacles.
TURN_BUFFER = 0.40  # Prefer extra room for Nav2 rounding corners on campus detours.
GRID_EPS = 1e-9  # In cell units. Treat touches at an edge or corner conservatively.
FRAME = 'pair360_map'
STATION = (-48.46, 119.61)


def _digest(value):
    data = json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)
    return hashlib.sha256(data.encode()).hexdigest()


def _number(value):
    if type(value) not in (float, int) or not abs(value) <= sys.float_info.max:
        raise ValueError('expected a finite number')
    return float(value)


def _xy(point):
    if isinstance(point, dict):
        point = (point.get('x'), point.get('y'))
    if not isinstance(point, (tuple, list)) or len(point) != 2:
        raise ValueError('expected [x, y]')
    return [_number(point[0]), _number(point[1])]


def _layer(yaml_path, name, hashes):
    """Read and hash the very same bytes. Only the v3 trinary profile is supported."""
    def read(ext):
        filename = name + ext
        path = yaml_path if ext == '.yaml' else yaml_path.parent / filename
        data = path.read_bytes()
        hashes[filename] = hashlib.sha256(data).hexdigest()
        return data

    meta = yaml.safe_load(read('.yaml'))
    images = [name + '.png']
    if name == 'sim_nogo':
        images.append('sim_nogo.pgm')
    if (not isinstance(meta, dict) or meta.get('image') not in images or
            meta.get('mode') != 'trinary' or meta.get('negate') != 0 or
            meta.get('resolution') != 0.1 or meta.get('free_thresh') != 0.1 or
            meta.get('occupied_thresh') != 0.65 or meta.get('frame_id', FRAME) != FRAME):
        raise ValueError(f'{name}: unsupported grid, thresholds, frame or image reference')
    origin = meta.get('origin')
    if not isinstance(origin, list) or len(origin) != 3 or origin[2] != 0:
        raise ValueError(f'{name}: expected an axis-aligned origin')
    ext = Path(meta['image']).suffix
    with Image.open(io.BytesIO(read(ext))) as image:
        # Pillow's PPM plugin also reads grayscale PGM.
        if (image.format != ('PPM' if ext == '.pgm' else 'PNG') or
                image.mode != 'L' or 'transparency' in image.info):
            raise ValueError(f'{name}: expected an opaque grayscale {ext} image')
        grid = np.asarray(image)
    if name == 'sim_nogo':
        # 44c6847 tools/map/sim_nogo_mask.py writes 0 and 205 only.
        # Earlier PNG fixtures also represented an unrestricted cell as white.
        allowed = (0, 205) if ext == '.pgm' else (0, 205, 254, 255)
        if not np.isin(grid, allowed).all():
            raise ValueError('sim_nogo: unsupported cell value')
    return [_number(v) for v in origin], grid


class CampusMap:
    """An immutable grid snapshot. Loading a changed bundle creates a new version."""

    @classmethod
    def load(cls, directory, *, sim_nogo_yaml=None):
        """Load a v3 bundle and optionally the simulator's separate terrain overlay."""
        directory = Path(directory).expanduser()
        hashes = {}
        layers = {key: directory / f'{key}.yaml' for key in ('map', 'keepout_mask')}
        if sim_nogo_yaml is not None:
            layers['sim_nogo'] = Path(sim_nogo_yaml).expanduser()
        elif any((directory / f'sim_nogo.{ext}').exists() for ext in ('yaml', 'pgm', 'png')):
            layers['sim_nogo'] = directory / 'sim_nogo.yaml'
        try:
            (origin, grid), *others = [_layer(path, key, hashes) for key, path in layers.items()]
        except (OSError, yaml.YAMLError) as exc:
            raise ValueError(f'invalid v3 map bundle: {exc}') from exc
        if any(o != origin or layer.shape != grid.shape for o, layer in others):
            raise ValueError('mismatched map and mask grids')
        # Unknown is closed on the base map and keepout. In the extra terrain
        # layer 205 leaves the previous decision intact, including all exclusions.
        road = others[0][1] >= 230
        terrain = others[1][1] == 0 if len(others) > 1 else None
        return cls(grid, road, origin, STATION, hashes, terrain)

    @classmethod
    def synthetic(cls):
        """A small test road. A wall at (4, 0) obstructs the second demo."""
        grid = np.full((201, 241), 254, np.uint8)
        grid[92:109, 139:142] = 0
        grid[32:49, 118:128] = 205
        road = np.ones_like(grid, dtype=bool)
        road[55:106, 60:71] = False
        hashes = {'synthetic': hashlib.sha256(grid.tobytes() + road.tobytes()).hexdigest()}
        return cls(grid, road, [-10.05, -10.05, 0.0], (0., 0.), hashes)

    def __init__(self, grid, road, origin, station, hashes, terrain=None):
        self.height, self.width = grid.shape
        self.origin, self.station, self.resolution = origin, list(station), 0.1
        self._synthetic = 'synthetic' in hashes
        self.sim_nogo = terrain is not None
        self._terrain = terrain
        if terrain is not None:
            self._keepout = ~road
            road = road & ~terrain
        rule = 'trinary-sweep-v2+nogo-205' if self.sim_nogo else 'trinary-sweep-v2'
        self.version = _digest([hashes, FRAME, origin, grid.shape, self.resolution, station,
                                BODY_RADIUS, CORRIDOR, rule])
        self._grid, self._road = grid, road
        # Pad the outside as occupied. Allow a half diagonal for each of the
        # robot and obstacle cells, plus a quarter-cell numerical margin.
        clearance = distance_transform_edt(np.pad((grid >= 230) & road, 1))[1:-1, 1:-1]
        margin = (math.sqrt(2) + .25) * self.resolution
        self._safe = clearance * self.resolution > BODY_RADIUS + margin
        self._preferred = (distance_transform_edt(self._safe) * self.resolution > TURN_BUFFER
                           if self.sim_nogo else None)
        self._guard_clear = None
        if self.sim_nogo:
            # Only occupied cells produce range returns. Keepout and terrain
            # still constrain the entire swept body but are not LiDAR walls.
            wall_clearance = distance_transform_edt(grid >= 90) * self.resolution
            self._guard_clear = self._preferred & (wall_clearance > STOP_SWEEP_M + margin)
        if not self.free(*self.station):
            raise ValueError('station is outside the safe road')
        self._png = None
        self._plans = {}

    def check_nav2_costmap(self, costmap):
        """Compare an actual nav_msgs/OccupancyGrid snapshot, never a saved verdict.

        The caller supplies a full global costmap after Nav2 activation. This
        startup check does not monitor ongoing ROS liveness or authenticate DDS.
        Synthetic unit-test roads have no campus layers and receive no evidence.
        """
        if self._synthetic:
            return None
        if self._terrain is None:
            raise ValueError('SIM_NOGO_REQUIRED')
        if costmap is None:
            raise ValueError('NAV2_COSTMAP_REQUIRED')
        try:
            info, header = costmap.info, costmap.header
            pos, rot = info.origin.position, info.origin.orientation
            sec, ns = header.stamp.sec, header.stamp.nanosec
            geometry = (_number(info.resolution), _number(pos.x), _number(pos.y), _number(pos.z),
                        _number(rot.x), _number(rot.y), _number(rot.z), abs(_number(rot.w)))
            expected = (self.resolution, *self.origin[:2], 0., 0., 0., 0., 1.)
            if (header.frame_id != FRAME or type(info.width) is not int or type(info.height) is not int or
                    (info.width, info.height) != (self.width, self.height) or
                    any(abs(a - b) > 1e-6 for a, b in zip(geometry, expected))):
                raise ValueError('NAV2_COSTMAP_GEOMETRY')
            if (type(sec) is not int or not 0 <= sec < 2**31 or
                    type(ns) is not int or not 0 <= ns < 1_000_000_000):
                raise ValueError('NAV2_COSTMAP_STAMP')
            data = np.array(costmap.data, copy=True)
        except (AttributeError, TypeError, OverflowError) as exc:
            raise ValueError('NAV2_COSTMAP_INVALID') from exc
        if (data.shape != (self.height * self.width,) or data.dtype.kind not in 'iu' or
                data.min() < -1 or data.max() > 100):
            raise ValueError('NAV2_COSTMAP_DATA')
        # ROS starts at the southwest corner. Image row zero is north.
        cost = data.reshape(self.height, self.width)[::-1]
        lethal = cost == 100
        if not self._keepout.any() or not lethal[self._keepout].all():
            raise ValueError('NAV2_KEEPOUT_MISMATCH')
        # An empty overlay or one fully obscured by earlier exclusions gives
        # no evidence that Nav2 actually blocked any additional campus road.
        added = self._terrain & ~self._keepout & (self._grid >= 230)
        if not added.any() or not lethal[self._terrain].all():
            raise ValueError('NAV2_SIM_NOGO_MISMATCH')
        if not lethal[self._grid < 90].all() or np.any((self._grid < 230) & ~lethal & (cost != -1)):
            raise ValueError('NAV2_STATIC_MAP_MISMATCH')
        u, v = self.world_to_pixel(self.station)
        if cost[v, u] != 0:
            raise ValueError('NAV2_STATION_BLOCKED')
        return dict(map_version=self.version, stamp_ns=sec * 1_000_000_000 + ns,
                    costmap_sha256=hashlib.sha256(data.astype(np.int8, copy=False).tobytes()).hexdigest(),
                    keepout_cells=int(self._keepout.sum()), sim_nogo_cells=int(self._terrain.sum()),
                    sim_nogo_road_cells=int(added.sum()),
                    free_safe_cells=int(np.count_nonzero(self._safe & (cost == 0))))

    def demo_points(self):
        """Return two independent examples. The longer one requires a detour."""
        if self._synthetic:
            pairs = [((0.75, 0.), (1.5, 0.)), ((2., 0.), (6., 0.))]
        else:
            pairs = [((-43.56, 120.61), (-43.56, 118.61)),
                     ((-42.46, 119.61), (21.9, 184.4))]
        return [[dict(name=f'W{i}', x=x, y=y, inspect=True, required=True)
                 for i, (x, y) in enumerate(pair, 1)] for pair in pairs]

    def metadata(self):
        return dict(version=self.version, width=self.width, height=self.height,
                    resolution=self.resolution, origin=list(self.origin),
                    station=list(self.station), frame=FRAME, sim_nogo=self.sim_nogo)

    def png(self):
        """North-up display only. Planning always uses the source resolution."""
        if self._png is None:
            pixels = np.empty((self.height, self.width, 3), np.uint8)
            pixels[:] = (198, 209, 211)
            pixels[self._grid < 230] = (225, 231, 233)
            pixels[self._grid < 90] = (83, 98, 107)
            pixels[self._road & (self._grid >= 230)] = (237, 207, 152)
            pixels[self._safe] = (244, 246, 239)
            if self.sim_nogo:
                pixels[self._terrain & ~self._keepout] = (170, 129, 145)
            data = io.BytesIO()
            Image.fromarray(pixels).save(data, format='PNG')
            self._png = data.getvalue()
        return self._png

    def world_to_pixel(self, point):
        x, y = _xy(point)
        u = math.floor((x - self.origin[0]) / self.resolution)
        v = self.height - 1 - math.floor((y - self.origin[1]) / self.resolution)
        if not (0 <= u < self.width and 0 <= v < self.height):
            raise ValueError('position outside map')
        return u, v

    def pixel_to_world(self, pixel):
        u, v = _xy(pixel)
        if not (u.is_integer() and v.is_integer() and 0 <= u < self.width and 0 <= v < self.height):
            raise ValueError('invalid pixel index')
        return [self.origin[0] + (u + 0.5) * self.resolution,
                self.origin[1] + (self.height - v - 0.5) * self.resolution]

    def free(self, x, y):
        try:
            self.world_to_pixel((x, y))
            u, v = (x - self.origin[0]) / self.resolution, (y - self.origin[1]) / self.resolution
            left, right = math.floor(u - GRID_EPS), math.floor(u + GRID_EPS)
            bottom, top = math.floor(v - GRID_EPS), math.floor(v + GRID_EPS)
            return (0 <= left <= right < self.width and 0 <= bottom <= top < self.height and
                    bool(self._safe[self.height - 1 - top:self.height - bottom, left:right + 1].all()))
        except (ValueError, OverflowError):
            return False

    def _samples(self, a, b, grid=None):
        if grid is None:
            grid = self._safe
        # Test every grid crossing and the open interval between each pair.
        # Fixed-distance samples can miss a short traversal near a cell corner.
        cuts = [[0., 1.]]
        for p, q, origin in zip(a, b, self.origin):
            if p == q:
                continue
            lo, hi = sorted(((p - origin) / self.resolution, (q - origin) / self.resolution))
            edges = np.arange(math.floor(lo) + 1, math.ceil(hi))
            cuts.append((origin + edges * self.resolution - p) / (q - p))
        t = np.unique(np.clip(np.concatenate(cuts), 0., 1.))
        t = np.sort(np.concatenate((t, (t[1:] + t[:-1]) * .5)))
        xy = a + t[:, None] * np.subtract(b, a)
        xy[0], xy[-1] = a, b
        cells = (xy - self.origin[:2]) / self.resolution
        # Check all incident cells on a boundary, even if a projected point
        # changes which side of that edge rounds down by a few ulps.
        left, bottom = np.floor(cells - GRID_EPS).astype(int).T
        right, top = np.floor(cells + GRID_EPS).astype(int).T
        safe = np.ones(len(xy), dtype=bool)
        for u in (left, right):
            for y in (bottom, top):
                safe &= grid[self.height - 1 - y.clip(0, self.height - 1), u.clip(0, self.width - 1)]
        return xy, safe

    def _clear(self, a, b, grid=None):
        return bool(self._samples(a, b, grid)[1].all())

    def _search(self, start, goal, grid):
        """Octile A* on the inflated grid, forbidding diagonal corner cuts."""
        costs, parent, queue = {start: 0}, {}, [(0, 0, start)]
        while queue:
            _, cost, cell = heapq.heappop(queue)
            if cell == goal:
                cells = [cell]
                while cell != start:
                    cell = parent[cell]
                    cells.append(cell)
                return reversed(cells)
            if cost != costs[cell]:
                continue
            x, y = cell
            for dx, dy in ((1, 0), (0, 1), (-1, 0), (0, -1),
                           (1, 1), (-1, 1), (-1, -1), (1, -1)):
                u, v = neighbor = x + dx, y + dy
                # The padded grid's entire boundary is blocked.
                if not grid[v, u]:
                    continue
                if dx and dy and not (grid[y, u] and grid[v, x]):
                    continue
                tentative = cost + (14 if dx and dy else 10)
                if tentative >= costs.get(neighbor, math.inf):
                    continue
                costs[neighbor], parent[neighbor] = tentative, cell
                du, dv = abs(goal[0] - u), abs(goal[1] - v)
                estimate = tentative + 10 * max(du, dv) + 4 * min(du, dv)
                heapq.heappush(queue, (estimate, tentative, neighbor))
        return None

    def plan(self, start, end):
        """Propose a new centreline. Rejoining an approved route never invokes A*."""
        a, b = _xy(start), _xy(end)
        if not (self.free(*a) and self.free(*b)):
            raise ValueError('unsafe start or destination')
        key = (tuple(a), tuple(b))
        if key in self._plans:
            return [list(p) for p in self._plans[key]]
        direct = self._clear(a, b)
        guard = self._guard_clear
        if direct and (guard is None or self._clear(a, b, guard)):
            return [a, b]
        # Try a wider detour first. The optional buffer must not disqualify
        # narrow roads. The hard sweep and the approved corridor never change.
        start_cell, end_cell = self.world_to_pixel(a), self.world_to_pixel(b)
        cells = None
        grids = (guard,) if direct else (guard, self._preferred, self._safe)
        for grid in grids:
            if grid is None or not self._clear(a, a, grid) or not self._clear(b, b, grid):
                continue
            cells = self._search(start_cell, end_cell, grid)
            if cells is not None:
                break
        if cells is None and direct:
            return [a, b]
        if cells is None:
            raise ValueError('no safe route between points')
        path = [a] + [self.pixel_to_world(c) for c in cells] + [b]
        # Remove redundant grid steps only when the entire new chord is clear.
        simplified = [a]
        for i in range(2, len(path)):
            if not self._clear(simplified[-1], path[i], grid):
                simplified.append(path[i - 1])
        simplified.append(b)
        if len(self._plans) >= 128:
            self._plans.clear()
        self._plans[key] = tuple(map(tuple, simplified))
        return simplified

    def _repair(self, original):
        """Retain safe drawn vertices. Bridge only runs of blocked samples."""
        path, blocked = [original[0]], False
        for a, b in zip(original, original[1:]):
            xy, safe = self._samples(a, b)
            for i in np.flatnonzero(safe[:-1] != safe[1:]):
                blocked = not safe[i + 1]
                if blocked:
                    cut = xy[i].tolist()
                    if path[-1] != cut:
                        path.append(cut)
                else:
                    path.extend(self.plan(path[-1], xy[i + 1].tolist())[1:])
            if not blocked and path[-1] != b:
                path.append(b)
        return path if len(path) > 1 else [original[0], original[-1]]

    def route(self, points, home=None):
        """Create an unapproved proposal. Every waypoint owns its incoming leg."""
        if not isinstance(points, (list, tuple)) or not 1 <= len(points) <= 200:
            raise ValueError('expected 1 to 200 waypoints')
        segments, start = [], list(self.station)
        for i, point in enumerate([*points, self.station if home is None else home], 1):
            spec = point if isinstance(point, dict) else {}
            last = i > len(points)
            name = 'HOME' if last else spec.get('name', f'W{i}')
            if not isinstance(name, str) or not name.strip() or (not last and name == 'HOME'):
                raise ValueError('invalid waypoint name')
            end = _xy(point)
            if not self.free(*end):
                raise ValueError(f'{name}: destination outside safe road')
            yaw = spec.get('yaw')
            if yaw is not None:
                yaw = _number(yaw)
            required = True if last else spec.get('required', True)
            inspect = False if last else spec.get('inspect', False)
            radius = _number(spec.get('radius', 0.2))
            if (type(inspect) is not bool or type(required) is not bool or
                    (inspect and not required) or not 0 < radius <= CORRIDOR):
                raise ValueError(f'{name}: invalid visit requirements')
            drawn = spec.get('original', [])
            if not isinstance(drawn, list) or len(drawn) > 2048:
                raise ValueError(f'{name}: invalid drawn path')
            original = [start]
            for vertex in [*drawn, end]:
                p = _xy(vertex)
                self.world_to_pixel(p)
                if original[-1] != p:
                    original.append(p)
            if len(original) == 1:
                original.append(end)
            try:
                path = self._repair(original) if drawn else self.plan(start, end)
                if not all(self._clear(a, b) for a, b in zip(path, path[1:])):
                    raise ValueError('unsafe swept path')
            except ValueError as exc:
                raise ValueError(f'{name}: {exc}') from exc
            segments.append(dict(name=name, x=end[0], y=end[1], yaw=yaw, radius=radius,
                                 inspect=inspect, required=required, path=path, original=original,
                                 corrected=path != original, corridor=CORRIDOR,
                                 correction_reason='UNSAFE_ROAD' if path != original else '',
                                 map_version=self.version))
            start = end
        return segments

    def approval(self, route):
        """Content binding for storage alongside a route ID and revision."""
        if not isinstance(route, list) or len(route) < 2 or route[-1].get('name') != 'HOME':
            raise ValueError('incomplete route')
        previous = self.station
        for segment in route:
            path = segment['path']
            if (segment.get('map_version') != self.version or len(path) < 2 or
                    path[0] != previous or path[-1] != _xy(segment) or
                    segment.get('corridor') != CORRIDOR or
                    not all(self.free(*_xy(p)) for p in path) or
                    not all(self._clear(a, b) for a, b in zip(path, path[1:]))):
                raise ValueError('invalid route or map revision')
            previous = path[-1]
        return _digest([self.version, route])

    def verify(self, route, token):
        try:
            return self.approval(route) == token
        except (ValueError, KeyError, TypeError, AttributeError, OverflowError):
            return False

    def rejoin(self, position, segment, corridor=CORRIDOR):
        """Project onto the active leg only. Never jump to another waypoint."""
        p = _xy(position)
        limit = min(CORRIDOR, _number(corridor), _number(segment.get('corridor', CORRIDOR)))
        if segment.get('map_version') != self.version or not self.free(*p):
            raise ValueError('unsafe position or map revision')
        path = [_xy(point) for point in segment['path']]
        if len(path) == 1:
            path.append(path[0])
        best = None
        for i, (a, b) in enumerate(zip(path, path[1:])):
            # Once the first reachable interval leaves the corridor, a later
            # intersection is a separate traversal even if it is closer.
            if best is not None and math.dist(p, a) > limit:
                break
            dx, dy = b[0] - a[0], b[1] - a[1]
            length2 = dx * dx + dy * dy
            dot = (p[0] - a[0]) * dx + (p[1] - a[1]) * dy
            t = min(1., max(0., dot / length2)) if length2 else 0.
            join = [a[0] + t * dx, a[1] + t * dy]
            distance = math.dist(p, join)
            if distance <= limit and (best is None or distance < best[0] - 1e-9):
                best = (distance, i, join)
        if best is None or not self.free(*best[2]) or not self._clear(p, best[2]):
            raise ValueError('cannot rejoin approved corridor')
        _, index, join = best
        result = [p]
        for point in [join, *path[index + 1:]]:
            if point != result[-1]:
                result.append(point)
        if (not all(self.free(*point) for point in result) or
                not all(self._clear(a, b) for a, b in zip(result, result[1:]))):
            raise ValueError('unsafe remaining path')
        return result

    def in_corridor(self, position, segment):
        try:
            self.rejoin(position, segment)
            return True
        except (ValueError, KeyError, TypeError, AttributeError, OverflowError):
            return False
