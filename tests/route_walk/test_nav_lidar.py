# SPDX-License-Identifier: Apache-2.0
"""Nav2 연결(G-009)의 시뮬레이터 쪽 코드 시험: 박스 지정 해석, 점군 광선 모양, MuJoCo 점군의 지면·장애물 구분, 회전 → 쿼터니언.

  ./docker/hn sim bash -c 'cd /workspace/hypernova && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /opt/hn-venv/bin/python -m pytest -p no:cacheprovider -q tests/route_walk'
"""
from __future__ import annotations

import math
import sys
import types
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "policies" / "route_walk"))

from nav_lidar import nav_lidar_pattern, parse_boxes, pattern_directions  # noqa: E402
from policy_io import load_policy_io  # noqa: E402

V1 = REPO / "policies" / "urdf_v1" / "policy_io.yaml"
V1_URDF = REPO / "description" / "hn_v1_hyper" / "hypernova_hyper.urdf"


def test_parse_boxes():
    assert parse_boxes("") == []
    b = parse_boxes(" -46,119.6,0.6,0.6,0.8 ; 1,2,0.5,0.4,0.3,90")
    assert b[0] == (-46.0, 119.6, 0.6, 0.6, 0.8, 0.0)
    assert b[1][:5] == (1.0, 2.0, 0.5, 0.4, 0.3) and math.isclose(b[1][5], math.pi / 2)
    for bad in ("1,2,3", "1,2,0,1,1", "1,2,1,1,-1"):
        with pytest.raises(ValueError):
            parse_boxes(bad)


def test_default_pattern_is_policy_lidar():
    io = load_policy_io(V1)
    p = nav_lidar_pattern(io)
    assert (p["frame"], p["h_res_deg"], p["channels"], p["max_distance_m"]) == ("front_lidar", 2.0, 15, 6.0)
    assert np.allclose(pattern_directions(p), io.lidar_ray_directions())
    q = nav_lidar_pattern(io, 1.0, 29, 15.0)
    assert len(pattern_directions(q)) == 29 * 121 and q["max_distance_m"] == 15.0


def test_mujoco_nav_lidar_separates_ground_and_box():
    mujoco = pytest.importorskip("mujoco")
    from nav_lidar import MujocoNavLidar

    io = load_policy_io(V1)
    xml = """<mujoco><asset><hfield name="g" nrow="41" ncol="41" size="4 4 1 0.1"/></asset><worldbody>
      <geom name="ground" type="hfield" hfield="g" group="0"/>
      <geom name="box" type="box" size="0.3 0.3 0.4" pos="2 0 0.4" group="2"/>
      <geom name="robot_part" type="sphere" size="0.1" pos="0 0 0.3" group="3"/></worldbody></mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    nl = MujocoNavLidar(io, V1_URDF, m, d, nav_lidar_pattern(io))
    pos, R = np.array([0.0, 0.0, 0.30]), np.eye(3)
    pts, obstacle = nl.scan(pos, R)
    p, Rl = nl.pose(pos, R)
    w = pts.astype(float) @ Rl.T + p
    on_box = (np.abs(w[:, 0] - 2.0) <= 0.31) & (np.abs(w[:, 1]) <= 0.31) & (w[:, 2] > 1e-3)
    assert on_box.sum() > 20 and obstacle[on_box].all()                 # 박스에 맞은 점은 모두 장애물
    flat = np.abs(w[:, 2]) < 1e-6
    assert flat.sum() > 100 and not obstacle[flat].any()                 # 평지(z = 0)에 맞은 점은 지면
    assert np.linalg.norm(pts, axis=1).max() <= 6.0 + 1e-6               # 최대 거리 안
    assert not (np.linalg.norm(w - [0, 0, 0.3], axis=1) < 0.11).any()   # 로봇 몸(group 3)에는 맞지 않음


class _FakeSceneQuery:
    """PhysX scene query 흉내: 평지 z = 0(지면), 박스 x 1.7..2.3·y ±0.3·z 0..0.8, 모든 광선이 0.05 m에서 맞는 로봇 몸."""

    def raycast_all(self, origin, direction, distance, report):
        o, d = np.asarray(origin, float), np.asarray(direction, float)
        hits = [(0.05, "/World/Robot/Geometry/FR_calf")]              # 로봇 몸이 먼저 맞음(걸러져야 함)
        if d[2] < 0:
            hits.append((-o[2] / d[2], "/World/PAIR360Ground"))
        lo, hi = np.array([1.7, -0.3, 0.0]), np.array([2.3, 0.3, 0.8])
        with np.errstate(divide="ignore", invalid="ignore"):
            t1, t2 = (lo - o) / d, (hi - o) / d
        tn, tf = np.nanmax(np.minimum(t1, t2)), np.nanmin(np.maximum(t1, t2))
        if tn <= tf and tn > 0:
            hits.append((tn, "/World/NavBoxes/box_01"))
        for dist, path in hits:
            if dist <= distance and not report(types.SimpleNamespace(distance=dist, collision=path)):
                break
        return True


def test_isaacsim_nav_lidar_filters_robot_and_separates_ground(monkeypatch):
    physx = types.ModuleType("omni.physx")
    physx.get_physx_scene_query_interface = lambda: _FakeSceneQuery()
    monkeypatch.setitem(sys.modules, "omni", types.ModuleType("omni"))
    monkeypatch.setitem(sys.modules, "omni.physx", physx)
    from nav_lidar import IsaacSimNavLidar

    io = load_policy_io(V1)
    nl = IsaacSimNavLidar(io, V1_URDF, nav_lidar_pattern(io))
    pos, R = np.array([0.0, 0.0, 0.30]), np.eye(3)
    pts, obstacle = nl.scan(pos, R)
    p, Rl = nl.pose(pos, R)
    w = pts.astype(float) @ Rl.T + p
    assert np.linalg.norm(pts, axis=1).min() > 0.06                      # 로봇 몸(0.05 m)에 맞은 점은 없음
    on_box = (np.abs(w[:, 0] - 2.0) <= 0.31) & (np.abs(w[:, 1]) <= 0.31) & (w[:, 2] > 1e-3)
    assert on_box.sum() > 20 and obstacle[on_box].all()                 # 박스에 맞은 점은 모두 장애물
    flat = np.abs(w[:, 2]) < 1e-6
    assert flat.sum() > 100 and not obstacle[flat].any()                 # 지면에 맞은 점은 지면
    assert on_box.sum() + flat.sum() == len(pts)


def test_quat_from_rot():
    pytest.importorskip("rclpy")
    try:
        from sim_nav import quat_from_rot
    except ImportError as e:                                             # hn_interfaces를 빌드하지 않은 환경
        pytest.skip(str(e))
    rng = np.random.default_rng(0)
    for _ in range(50):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        x, y, z, w = q
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        got = np.array(quat_from_rot(R))
        assert np.allclose(got, q, atol=1e-9) or np.allclose(got, -q, atol=1e-9)
