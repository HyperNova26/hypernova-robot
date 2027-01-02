# SPDX-License-Identifier: Apache-2.0
"""Live global costmap checks with a single control owner in the campus SIM."""
from copy import deepcopy
from dataclasses import dataclass
import math
import time

import numpy as np

from .route import BODY_RADIUS


MAX_AGE_MS = 2500  # Nav2 publishes the full global grid at 1 Hz.


def _ms():
    return time.monotonic_ns() // 1_000_000


def _writer(writers):
    """Pin the sole discovered endpoint. Jazzy rclpy does not authenticate the sender."""
    if not writers or len(writers) != 1:
        return None
    endpoint = writers[0]
    if (getattr(endpoint, 'node_name', None) != 'global_costmap' or
            getattr(endpoint, 'node_namespace', None) != '/global_costmap'):
        return None
    try:
        raw = endpoint.endpoint_gid
        if not raw or isinstance(raw, int):
            return None
        gid = bytes(raw)
    except (AttributeError, ValueError, TypeError, OverflowError):
        return None
    return gid if any(gid) else None


@dataclass(frozen=True)
class _PreparedGrid:
    gid: bytes | None
    sim_ns: int
    received_ms: int
    grid: object
    proof: dict | None = None
    cost: np.ndarray | None = None
    error: str = ''


class CampusGuard:
    """Call receive on a full grid and ready on each control tick before clear.

    Initial incomplete maps can be retried. Once admitted, integrity or freshness
    loss requires a new guard and startup check. Dynamic obstacles instead block
    only positions whose footprint would intersect them.
    """

    def __init__(self, campus):
        if not campus.sim_nogo:
            raise ValueError('SIM_NOGO_REQUIRED')
        self.campus, self._version = campus, campus.version
        self.reason, self.latched = 'NAV2_COSTMAP_WAITING', False
        self.grid = self.evidence = self._cost = self.age_ms = None
        self.first_block = None
        self._gid = self._stamp = self._received = self._received_sim = None
        self._wall_deadline = 0
        self._last_sim = self._last_now = -1
        # Same disk and cell-centre allowance as the static CampusMap sweep.
        radius = BODY_RADIUS / campus.resolution + math.sqrt(2) + .25
        n = math.ceil(radius)
        y, x = np.mgrid[-n:n + 1, -n:n + 1]
        inside = x * x + y * y <= radius * radius
        self._du, self._dv = x[inside], y[inside]

    def _reject(self, reason):
        if not self.latched:
            self.reason = reason
            self.latched = self._gid is not None
            self.grid = self.evidence = self._cost = None
        return False

    def _check(self, gid, sim_ns, now):
        if (type(sim_ns) is not int or type(now) is not int or sim_ns < 0 or now < 0 or
                sim_ns < self._last_sim or now < self._last_now):
            return self._reject('NAV2_CLOCK_INVALID')
        self._last_sim, self._last_now = sim_ns, now
        if self._stamp is not None:
            self.age_ms = max(now - self._received, (sim_ns - self._stamp) // 1_000_000)
        if self.latched:
            return False
        if not gid or (self._gid is not None and gid != self._gid):
            return self._reject('NAV2_COSTMAP_WRITER')
        if self.campus.version != self._version:
            return self._reject('NAV2_MAP_CHANGED')
        if self.age_ms is not None and self.age_ms >= MAX_AGE_MS:
            return self._reject('NAV2_COSTMAP_STALE')
        return True

    def receive(self, grid, writers, *, sim_ns, now_ms=None):
        """Validate each 1 Hz sample, including any gap before its arrival."""
        received = _ms()
        now = received if now_ms is None else now_ms
        gid = _writer(writers)
        if not self._check(gid, sim_ns, now):
            return False
        sample = self._validate(grid, gid, sim_ns, now)
        return self._admit(sample, sim_ns, now, received)

    def prepare(self, grid, writers, *, sim_ns, received_ms):
        """Executor only. Capture the endpoint and own the message before validation."""
        gid = _writer(writers)
        return self._validate(deepcopy(grid), gid, sim_ns, received_ms)

    def _validate(self, grid, gid, sim_ns, received_ms):
        # Only the immutable campus layers are shared with the control owner.
        try:
            proof = self.campus.check_nav2_costmap(grid)
        except ValueError as exc:
            return _PreparedGrid(gid, sim_ns, received_ms, grid, error=str(exc))
        cost = np.array(grid.data, dtype=np.int8, copy=True).reshape(
            self.campus.height, self.campus.width)[::-1]
        return _PreparedGrid(gid, sim_ns, received_ms, grid, proof, cost)

    def apply(self, sample, *, sim_ns):
        """Control owner only. Polls may have advanced while validation ran."""
        now = _ms()
        if not self._check(sample.gid, sim_ns, now):
            return False
        if (type(sample.sim_ns) is not int or type(sample.received_ms) is not int or
                not 0 <= sample.sim_ns <= sim_ns or not 0 <= sample.received_ms <= now or
                (self._received is not None and
                 (sample.received_ms < self._received or sample.sim_ns < self._received_sim))):
            return self._reject('NAV2_CLOCK_INVALID')
        return self._admit(sample, sim_ns, now, sample.received_ms)

    def _admit(self, sample, sim_ns, now, wall_received):
        if sample.error:
            return self._reject(sample.error)
        stamp = sample.proof['stamp_ns']
        if not 0 < stamp <= sample.sim_ns:
            return self._reject('NAV2_COSTMAP_STAMP')
        if self._stamp is not None and stamp <= self._stamp:
            return self._reject('NAV2_COSTMAP_REPLAY')
        age = max(now - sample.received_ms, (sim_ns - stamp) // 1_000_000)
        if age >= MAX_AGE_MS:
            return self._reject('NAV2_COSTMAP_STALE')
        self._gid, self._stamp, self._cost = sample.gid, stamp, sample.cost
        self._received, self._received_sim = sample.received_ms, sample.sim_ns
        self._wall_deadline = wall_received + MAX_AGE_MS
        self.age_ms = age
        self.grid, self.evidence, self.reason = sample.grid, sample.proof, 'READY'
        return True

    def ready(self, writers, *, sim_ns, now_ms=None):
        """Check graph and both ages, without refreshing the measurement."""
        now = _ms() if now_ms is None else now_ms
        return self._check(_writer(writers), sim_ns, now) and self._cost is not None

    def position_fault(self, x, y):
        """A grid can expire between ready() and a position check within the same tick."""
        if self.clear(x, y):
            return ""
        if self.reason != 'READY':
            return self.reason
        # The next 1 Hz grid may look clear by the time gait has settled. Keep
        # the first live obstruction separately from the final grid and status.
        if self.first_block is None and self.campus.free(x, y):
            u, v = self.campus.world_to_pixel((x, y))
            cells = self._cost[v + self._dv, u + self._du]
            self.first_block = dict(stamp_ns=self._stamp, xy=[float(x), float(y)],
                                    costmap_sha256=self.evidence['costmap_sha256'],
                                    center_cost=int(self._cost[v, u]),
                                    lethal_cells=int(np.count_nonzero(cells >= 100)),
                                    unknown_cells=int(np.count_nonzero(cells < 0)))
        return 'NAV2_POSITION_BLOCKED'

    def clear(self, x, y):
        """Test one body-centre position against the last tick's validated grid."""
        if self._cost is None:
            return False
        # A stalled executor must not leave a reusable position approval.
        now = _ms()
        if now >= self._wall_deadline:
            self.age_ms = MAX_AGE_MS + now - self._wall_deadline
            return self._reject('NAV2_COSTMAP_STALE')
        if not self.campus.free(x, y):
            return False
        u, v = self.campus.world_to_pixel((x, y))
        cells = self._cost[v + self._dv, u + self._du]
        # Nav2's 99 marks the inscribed region. Only test that value at the
        # centre to avoid applying the inflated footprint a second time.
        return bool(self._cost[v, u] < 99 and cells.min() >= 0 and cells.max() < 100)
