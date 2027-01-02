# SPDX-License-Identifier: Apache-2.0
"""M11 experiments on the M10 gait controller. No additional command writer."""
import math
import time

import numpy as np

from localization_trial import LARGE_M, SMALL_M, LocalizationTrial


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


class Bias:
    """Accept sub-millimetre numerical error, reject a mismatched LiDAR pose."""

    def __init__(self, world, stack):
        self.trial = LocalizationTrial(world.nav)
        stack.callback(self.trial.close)
        self.bias = 0.
        self.start = self.injected = self.restored = None

    def step(self, k, world, obs, sample):
        self.trial.observe(world.driver.diag)
        sample["bias_m"] = self.bias
        if self.start is None and obs.speed > .2:
            self.start, self.bias = k + 1, SMALL_M
        elif (self.start is not None and self.injected is None and k - self.start >= 50
              and math.dist(obs.xy, world.driver.patrol.map.station) > .85 and obs.speed > .2):
            assert obs.safe and self.trial.evidence()["small"]
            self.injected, self.bias = k + 1, LARGE_M
        elif self.injected is not None and self.restored is None and k - self.injected >= 12:
            self.restored, self.bias = k + 1, 0.
        self.trial.set_bias(self.bias)

    def finish(self, client, world):
        evidence = self.trial.verify()
        evidence.update(small_step=self.start, large_step=self.injected, restored_step=self.restored)
        assert world.driver.diag["reason"] == "HELD" and physical_stop(world)
        return dict(localization=evidence, injection_step=self.injected,
                    resume_rejected=reject_resume(client, "NAV2_NOT_READY"))


class Crossing:
    """Observe a real Nav2 map change, then request a fresh attempt on the same run."""

    def __init__(self):
        self.injected = self.held = self.stopped = self.clear = self.resumed = None
        self.initial_generation = self.rejected = None
        self.occupied_stamp = self.clear_stamp = None
        self.occupied_cells = 0
        self.min_gap = None

    def step(self, k, world, obs, sample):
        from moving_obstacle import BODY_RADIUS, RADIUS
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

    def wait(self, k, world, client, stopped):
        """Never rearm on detection loss. Require explicit, post-clear operator action."""
        d = world.driver
        assert d.patrol.state["reason"] == "MOVING_OBSTACLE"
        if self.held is None:
            self.held = k
            self.rejected = reject_resume(client, "MOVING_OBSTACLE")
        if (k-self.held) % 50 == 0:
            o = world.crossing
            print("M11 crossing wait", k, "stopped", stopped, "visible", o.visible, "clear", o.cleared,
                  "map", world.campus_monitor.guard.clear(*o.crossing.tolist()),
                  "occupied_stamp_ns", self.occupied_stamp, flush=True)
        assert k - self.held <= 600, "crossing did not clear in 12 s"
        if stopped and self.stopped is None:
            self.stopped = k
        if not world.crossing_clear(stopped):
            self.clear = None
            return
        if self.clear is None:
            self.clear = k
        if k - self.clear >= 25:
            assert self.occupied_stamp and d.canceled == 1 and not d.goal
            assert d.patrol.state["queue_state"] == "HELD" and not d.motion.active
            self.clear_stamp = world.campus_monitor.guard.evidence["stamp_ns"]
            assert self.clear_stamp > self.occupied_stamp
            assert not lethal_cells(world.campus_monitor.guard, world.crossing.crossing)
            client.beat()
            client.command("resume")
            self.resumed = k
            print("M11 crossing requested resume", k, flush=True)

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
