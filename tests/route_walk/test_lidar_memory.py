# SPDX-License-Identifier: Apache-2.0
"""policy_io schema 2 로더와 LiDAR 기억 height map(policies/route_walk/lidar_memory.py) 회귀 시험.

robot venv(/opt/hn-venv: numpy, pyyaml, mujoco)에서 돌립니다. torch 학습 구현과 같은지 보는 시험은 Isaac Lab Python
(/opt/isaaclab-venv)에서만 돌고, 다른 곳에서는 건너뜁니다.

  ./docker/hn sim env PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /opt/hn-venv/bin/python -m pytest /workspace/hypernova/tests/route_walk -q
  ./docker/hn sim env PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /opt/isaaclab-venv/bin/python -m pytest /workspace/hypernova/tests/route_walk -q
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

from lidar_memory import (  # noqa: E402
    HeightField, HeightfieldRaycaster, LidarMemoryHeightMap, LidarSensor, lidar_mount_from_urdf)
from policy_io import PolicyIOError, load_policy_io  # noqa: E402

V0 = REPO / "policies" / "urdf_v0" / "policy_io.yaml"
V1 = REPO / "policies" / "urdf_v1" / "policy_io.yaml"
V1_URDF = REPO / "description" / "hn_v1_hyper" / "hypernova_hyper.urdf"


# ------------------------------------------------------------------------------------------------ 로더
def test_schema1_grid_unchanged():
    io = load_policy_io(V0)
    assert (io.schema, io.hs_method, io.hs_center, io.lidar) == (1, "gt_raycast", (0.0, 0.0), None)
    off = io.height_scan_offsets()
    assert off.shape == (187, 2)
    assert np.allclose(off[0], [-0.8, -0.5]) and np.allclose(off[1], [-0.7, -0.5]) and np.allclose(off[-1], [0.8, 0.5])


def test_schema2_loader():
    io = load_policy_io(V1)
    assert (io.schema, io.obs_dim, io.hs_method, io.lidar_link) == (2, 235, "lidar_memory", "front_lidar")
    assert io.obs_terms[0].name == "base_lin_vel" and io.obs_terms[-1].source == "height_scan"
    off = io.height_scan_offsets()
    assert np.allclose(off[0], [-0.35, -0.5]) and np.allclose(off[-1], [1.25, 0.5])
    # 몸통 중심 격자(상태 판정기용)는 schema 1과 같은 칸
    assert np.allclose(io.height_scan_offsets(center=(0.0, 0.0)), load_policy_io(V0).height_scan_offsets())


def test_lidar_ray_pattern_matches_isaaclab_order():
    io = load_policy_io(V1)
    d = io.lidar_ray_directions()
    assert d.shape == (15 * 61, 3)                                     # Isaac Lab: ceil(120 / 2) + 1 = 61개
    assert np.allclose(np.linalg.norm(d, axis=1), 1.0)
    el, az = np.degrees(np.arcsin(d[:, 2])), np.degrees(np.arctan2(d[:, 1], d[:, 0]))
    assert np.isclose(el[0], -17.5) and np.isclose(az[0], -60.0)        # 세로가 바깥 반복, 가로가 안쪽 반복
    assert np.isclose(az[60], 60.0) and np.isclose(el[61], -15.0) and np.isclose(el[-1], 17.5)


def test_schema2_rejects_unknown_method(tmp_path):
    import yaml

    raw = yaml.safe_load(V1.read_text(encoding="utf-8"))
    raw["height_scan"]["method"] = "magic"
    p = tmp_path / "bad.yaml"
    p.write_text(yaml.safe_dump(raw, allow_unicode=True), encoding="utf-8")
    with pytest.raises(PolicyIOError):
        load_policy_io(p)


def test_lidar_mount_from_urdf():
    pos, R = lidar_mount_from_urdf(V1_URDF, "trunk", "front_lidar")
    assert np.allclose(pos, [0.16, 0.0, 0.10])
    fwd = R @ np.array([1.0, 0.0, 0.0])                                  # 센서 +X가 아래로 15°
    assert math.isclose(math.degrees(math.atan2(-fwd[2], fwd[0])), 15.0, abs_tol=1e-4)


# ------------------------------------------------------------------------------------------------ 광선
def _brute(z, vx0, vy0, res, diag, o, d, max_dist):
    """모든 삼각형과 직접 교차(Möller–Trumbore). 가장 가까운 t, 없으면 inf."""
    ny, nx = z.shape
    best = math.inf
    for j in range(ny - 1):
        for i in range(nx - 1):
            p = {(a, b): np.array([vx0 + (i + a) * res, vy0 + (j + b) * res, z[j + b, i + a]]) for a in (0, 1) for b in (0, 1)}
            tris = ([p[0, 0], p[1, 0], p[1, 1]], [p[0, 0], p[1, 1], p[0, 1]]) if diag == "A" else \
                   ([p[0, 0], p[1, 0], p[0, 1]], [p[1, 0], p[1, 1], p[0, 1]])
            for a, b, c in tris:
                e1, e2 = b - a, c - a
                h = np.cross(d, e2)
                det = e1 @ h
                if abs(det) < 1e-14:
                    continue
                s = o - a
                u = (s @ h) / det
                q = np.cross(s, e1)
                v = (d @ q) / det
                t = (e2 @ q) / det
                if u >= -1e-12 and v >= -1e-12 and u + v <= 1 + 1e-12 and 0 <= t <= max_dist:
                    best = min(best, t)
    return best


@pytest.mark.parametrize("diag", ["A", "B"])
def test_raycaster_matches_brute_force(diag):
    rng = np.random.default_rng(0)
    z = rng.uniform(-0.3, 0.3, (9, 11))
    rc = HeightfieldRaycaster([HeightField(z, 2.0, -1.0, 0.25, diag)])
    o = np.array([3.0, -0.2, 1.2])
    d = rng.normal(size=(60, 3))
    d[:, 2] = -np.abs(d[:, 2]) - 0.2
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    hits = rc.cast(o, d, 4.0)
    for k in range(len(d)):
        t = _brute(z, 2.0, -1.0, 0.25, diag, o, d[k], 4.0)
        got = np.linalg.norm(hits[k] - o) if np.isfinite(hits[k]).all() else math.inf
        assert (math.isinf(t) and math.isinf(got)) or abs(t - got) < 1e-9, (k, t, got)


def test_raycaster_misses():
    rc = HeightfieldRaycaster([HeightField(np.zeros((5, 5)), 0.0, 0.0, 1.0, "A")])
    o = np.array([2.0, 2.0, 1.0])
    hits = rc.cast(o, np.array([[0, 0, 1.0], [0, 0, -1.0], [1.0, 0, 0]]), 0.5)   # 위, 아래(최대 거리 0.5 < 1), 수평
    assert not np.isfinite(hits).any()
    assert np.allclose(rc.cast(o, np.array([[0, 0, -1.0]]), 2.0), [[2.0, 2.0, 0.0]])


def test_raycaster_from_mujoco_matches_mj_ray():
    mujoco = pytest.importorskip("mujoco")
    rng = np.random.default_rng(1)
    elev = rng.uniform(0.0, 1.0, (12, 14))
    xml = f"""<mujoco><asset><hfield name="g" nrow="12" ncol="14" size="1.3 1.1 0.4 0.1"
      elevation="{' '.join(f'{v:.6f}' for v in elev.ravel())}"/></asset>
      <worldbody><geom type="hfield" hfield="g" pos="0.5 -0.3 0.2"/></worldbody></mujoco>"""
    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    rc = HeightfieldRaycaster.from_mujoco(m, d)
    o = np.array([0.4, -0.2, 1.0])
    dirs = rng.normal(size=(80, 3))
    dirs[:, 2] = -np.abs(dirs[:, 2]) - 0.3
    dirs /= np.linalg.norm(dirs, axis=1, keepdims=True)
    hits = rc.cast(o, dirs, 3.0)
    gid = np.zeros(1, np.int32)
    for k in range(len(dirs)):
        ref = mujoco.mj_ray(m, d, o, dirs[k], np.array([1, 0, 0, 0, 0, 0], np.uint8), 1, -1, gid)
        got = np.linalg.norm(hits[k] - o) if np.isfinite(hits[k]).all() else -1.0
        if 0 <= ref <= 3.0:
            assert abs(ref - got) < 1e-9, (k, ref, got)
        else:
            assert got < 0, (k, ref, got)


# ------------------------------------------------------------------------------------------------ 기억 height map
def test_memory_flat_ground_and_reset():
    io = load_policy_io(V1)
    rc = HeightfieldRaycaster([HeightField(np.zeros((61, 61)), -3.0, -3.0, 0.1, "A")])
    sensor = LidarSensor(io, V1_URDF, rc)
    mem = LidarMemoryHeightMap(io)
    feet = np.array([[0.2, 0.15, 0.025], [0.2, -0.15, 0.025], [-0.2, 0.15, 0.025], [-0.2, -0.15, 0.025]])
    base, R = np.array([0.0, 0.0, 0.30]), np.eye(3)
    calls = []

    def scan():
        calls.append(1)
        return sensor.scan(base, R)

    for _ in range(10):
        g = mem.update(base[:2], 0.0, feet, scan)
    assert len(calls) == 4                                   # tick 0, 1, 2, 3 (0.05 s마다, 정책 0.02 s)
    assert np.allclose(g, 0.0, atol=1e-9)                    # 본 칸 = 지면 0, 못 본 칸 = 발끝 평면(0.025 - 반지름 0.025)
    seen = mem.last_source > 0
    assert 0 < seen.sum() < mem.C                            # 앞쪽 일부만 LiDAR로 보임(몸통 아래는 발끝 평면)
    xs = io.height_scan_offsets()[:, 0]
    assert xs[seen].min() > 0.6                              # 선 자세에서 바닥은 trunk 앞 약 0.79 m부터 보임
    mem.reset()
    feet_up = feet + [0, 0, 0.1]
    g = mem.update(base[:2], 0.0, feet_up, lambda: np.full((len(sensor.dirs), 3), np.inf))
    assert np.allclose(g, 0.1, atol=1e-9) and (mem.last_source == 0).all()   # reset 뒤 기억 없음 → 발끝 평면만


def test_memory_matches_torch_training_term():
    """학습 구현(policies/common/heightmap.py)과 같은 입력을 넣어 같은 값을 내는지(원점 근처, float32 반올림 차이 없음)."""
    torch = pytest.importorskip("torch")
    pytest.importorskip("isaaclab.managers")
    sys.path.insert(0, str(REPO))
    from policies.common.heightmap import lidar_memory_height_scan

    io = load_policy_io(V1)
    lid, R = io.lidar, 915
    st = {}

    class P:
        def __init__(self, t):
            self.torch = t

    data = type("D", (), {"root_pos_w": property(lambda s: P(st["pos"])), "root_quat_w": property(lambda s: P(st["quat"])),
                          "body_pos_w": property(lambda s: P(st["feet"]))})()
    robot = types.SimpleNamespace(data=data, find_bodies=lambda rx: ([0, 1, 2, 3], list(io.foot_links)))
    lidar = types.SimpleNamespace(data=type("L", (), {"ray_hits_w": property(lambda s: P(st["hits"]))})())
    ref = types.SimpleNamespace(data=type("H", (), {"pos_w": property(lambda s: P(st["pos"]))})())

    class Scene(dict):
        pass

    scene = Scene(robot=robot)
    scene.sensors = {"mlx_lidar": lidar, "height_scanner": ref}
    env = types.SimpleNamespace(num_envs=1, device="cpu", step_dt=io.policy_dt, common_step_counter=0, scene=scene)
    cfg = types.SimpleNamespace(params={
        "lidar_cfg": types.SimpleNamespace(name="mlx_lidar"), "ref_sensor_cfg": types.SimpleNamespace(name="height_scanner"),
        "grid_size": io.hs_size, "grid_offset_x": io.hs_center[0], "resolution": io.hs_res, "memory_s": lid["memory_s"],
        "scan_period_s": lid["scan_period_s"], "foot_body_regex": ".*_foot", "foot_radius": lid["foot_radius_m"],
        "foot_window_s": lid["foot_window_s"], "offset": io.hs_offset, "range_noise_m": 0.0})
    term = lidar_memory_height_scan(cfg, env)
    mem = LidarMemoryHeightMap(io)
    rng = np.random.default_rng(1)
    x, y, yaw, z = 0.0, 0.0, 0.3, 0.30
    feet_local = np.array([[0.2, 0.15], [0.2, -0.15], [-0.2, 0.15], [-0.2, -0.15]])
    worst = 0.0
    for k in range(400):
        if k == 200:
            term.reset()
            mem.reset()
        x, y, yaw = x + 0.01 * math.cos(yaw), y + 0.01 * math.sin(yaw), yaw + rng.normal(0, 0.02)
        c, s = math.cos(yaw), math.sin(yaw)
        rot = lambda p: np.stack([x + c * p[:, 0] - s * p[:, 1], y + s * p[:, 0] + c * p[:, 1]], 1)  # noqa: E731
        feet = np.concatenate([rot(feet_local), (0.025 + 0.04 * np.abs(np.sin(k * 0.3 + np.arange(4))))[:, None]], 1)
        loc = np.stack([rng.uniform(-0.6, 1.6, R), rng.uniform(-0.7, 0.7, R)], 1)
        hits = np.concatenate([rot(loc), (0.05 * np.sin(3 * loc[:, 0]) + rng.normal(0, 0.01, R))[:, None]], 1)
        hits[rng.random(R) < 0.2] = np.inf
        hits, feet = hits.astype(np.float32), feet.astype(np.float32)
        st.update(pos=torch.tensor([[x, y, z]], dtype=torch.float32), quat=torch.tensor([[0, 0, math.sin(yaw / 2), math.cos(yaw / 2)]], dtype=torch.float32),
                  feet=torch.from_numpy(feet[None]), hits=torch.from_numpy(hits[None]))
        env.common_step_counter = k
        want = term(env, **cfg.params)[0].numpy()
        got = np.float32(z) - mem.update([x, y], yaw, feet.astype(np.float64), lambda: hits.astype(np.float64)) - io.hs_offset
        worst = max(worst, float(np.abs(want - got).max()))
    assert term.scan_count == mem.scan_count
    assert worst < 1e-5, worst
