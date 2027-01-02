# SPDX-License-Identifier: Apache-2.0
"""Deterministic v3 sensor sweep. No DDS, physics, recorded trajectories or robot."""
import math
import os
from pathlib import Path

import numpy as np
import pytest


def _motion(campus):
    """One continuous 50 Hz run, including both returns and the turn between routes."""
    xy, yaw = campus.station, 0.
    for _ in range(36):
        yield xy, yaw, 0., 0.
    first, second = campus.demo_points()
    for points in (first, second):
        for leg in campus.route(points):  # Replan W1, W2 and HOME on the loaded masks.
            for end in leg["path"][1:]:
                turn = math.remainder(math.atan2(end[1]-xy[1], end[0]-xy[0])-yaw, math.tau)
                n = max(1, math.ceil(abs(turn)*50/.8))
                for _ in range(n):
                    yaw += turn/n
                    yield xy, yaw, 0., turn*50/n
                distance = math.dist(xy, end)
                n = max(1, math.ceil(distance*50/.45))
                for point in np.linspace(xy, end, n+1)[1:]:
                    xy = point.tolist()
                    yield xy, yaw, distance*50/n, 0.
        assert xy == campus.station


def test_v3_position_survives_sparse_near_scan_on_both_demo_routes(monkeypatch):
    data = Path(os.getenv("HN_DATA_DIR") or "~/hypernova-data").expanduser()
    base = data/"nav2_v3"
    terrain = data/"pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml"
    if not all((base/name).is_file() for name in ("map.yaml", "map.png", "keepout_mask.yaml", "keepout_mask.png")):
        pytest.skip(f"optional PAIR360 v3 map and keepout mask missing from {base}")
    if not terrain.is_file() or not any(terrain.with_suffix(ext).is_file() for ext in (".pgm", ".png")):
        pytest.skip(f"optional v3 terrain overlay missing from {terrain.parent}")

    pytest.importorskip("mujoco", reason="the M36 CampusSensors module imports the MuJoCo SIM fixture")
    root = Path(__file__).resolve().parents[2]
    for folder in ("policies", "runtime", "tools", "firmware/hn_control/sim", "ros_pkgs/hn_patrol",
                   "ros_pkgs/hn_patrol/sim"):
        monkeypatch.syspath_prepend(str(root/folder))
    from hn_patrol.localization import RANGE_M, ScanLocalizer
    from hn_patrol.perception import Perception
    from hn_patrol.route import CampusMap
    from sim_models.patrol_plant import CampusSensors
    from sim_models.sensor_plant import dock_prior

    campus = CampusMap.load(base, sim_nogo_yaml=terrain)
    sensor = CampusSensors(campus, "route12")
    perception = Perception(campus, dock_prior(campus), bidirectional=True, independent_position=True)
    near_only = ScanLocalizer(campus, dock_prior(campus))
    assert RANGE_M == 3.
    sparse_fixes = 0
    for step, (xy, yaw, speed, omega) in enumerate(_motion(campus), 1):
        t = step/50
        # Truth drives the synthetic rays and the error oracle only. Both
        # estimators receive identical biased odometry and 10 Hz near scans.
        sensor.pose = np.array([*xy, yaw])
        twist = (1.011*speed, 0., .998*omega)
        raw = sensor._scan(-1.) if step % 5 == 1 else None
        near, fix = sensor.sample(t, twist, raw)
        estimate = perception.measure(t, twist, near, position=fix)
        near_only.predict(t, twist)
        if raw is not None:
            assert np.array_equal(near, np.minimum(raw, RANGE_M))
            near_only.correct(t, near)
            if np.count_nonzero(near < RANGE_M) < 8 and fix is not None:
                sparse_fixes += 1
        status = perception.status(t)
        assert status["ready"] and not status["latched"] and status["mode"] == "TRACKING", (step, xy, status)
        assert math.dist(estimate[:2], xy) <= campus.resolution, (step, xy, estimate)
        assert abs(math.remainder(estimate[2]-yaw, math.tau)) <= .2, (step, yaw, estimate)

    # Prove the sweep exercised the old five-metre dead-reckoning limit.
    assert near_only.mode == "LOST" and near_only.distance >= 5.
    assert sparse_fixes > 0
