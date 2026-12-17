# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""시험용 합성 scan. ML-X 120을 흉내 낸 광선(시야 120° x 35°)을 높이 함수 지형과 축 정렬 상자에 쏩니다.

장착은 v1 URDF `front_lidar_joint`(trunk 기준 xyz 0.16 0 0.10, pitch 15° 아래)이고, 몸통은 지면 위 0.30 m입니다.
결과는 센서 frame 점, 변환(센서 → world, 몸통 → world), 점마다 정답(맞은 물체 이름)입니다. world z가 연직 위입니다.
"""
from __future__ import annotations

import math

import numpy as np

from hn_ground_seg.core import make_transform, rpy_matrix

MOUNT_XYZ = (0.16, 0.0, 0.10)
MOUNT_PITCH = 0.2617994
BASE_HEIGHT = 0.30


def ray_dirs(h_fov=120.0, v_fov=35.0, h_n=301, v_n=56) -> np.ndarray:
    h = np.deg2rad(np.linspace(-h_fov / 2, h_fov / 2, h_n))
    v = np.deg2rad(np.linspace(-v_fov / 2, v_fov / 2, v_n))
    vv, hh = np.meshgrid(v, h, indexing="ij")
    return np.stack([np.cos(vv) * np.cos(hh), np.cos(vv) * np.sin(hh), np.sin(vv)], -1).reshape(-1, 3)


def flat(x, y):
    return np.zeros_like(x)


def ramp(start_x, deg):
    s = math.tan(math.radians(deg))
    return lambda x, y: np.where(x > start_x, (x - start_x) * s, 0.0)


def curb(at_x, height):
    return lambda x, y: np.where(x > at_x, height, 0.0)


def _terrain_hit(o, d, fn, max_range, step=0.02, chunk=1024):
    """광선이 처음 지형 아래로 들어가는 거리(없으면 inf). 거친 진행 뒤 이분법. 메모리 때문에 광선을 나눠 계산합니다."""
    if len(d) > chunk:
        return np.concatenate([_terrain_hit(o, d[i:i + chunk], fn, max_range, step, chunk) for i in range(0, len(d), chunk)])
    t = np.arange(step, max_range + step, step)
    px = o[0] + d[:, None, 0] * t
    py = o[1] + d[:, None, 1] * t
    pz = o[2] + d[:, None, 2] * t
    below = pz <= fn(px, py)
    hit = below.any(1)
    first = np.argmax(below, 1)
    lo = np.where(first > 0, t[np.maximum(first - 1, 0)], 0.0)
    hi = t[first]
    for _ in range(10):
        mid = (lo + hi) / 2
        p = o + d * mid[:, None]
        b = p[:, 2] <= fn(p[:, 0], p[:, 1])
        hi, lo = np.where(b, mid, hi), np.where(b, lo, mid)
    return np.where(hit, hi, np.inf)


def _box_hit(o, d, lo, hi):
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / d
        t1 = (np.asarray(lo) - o) * inv
        t2 = (np.asarray(hi) - o) * inv
    tmin = np.nanmax(np.minimum(t1, t2), 1)
    tmax = np.nanmin(np.maximum(t1, t2), 1)
    return np.where((tmax >= tmin) & (tmax > 0), np.maximum(tmin, 0.0), np.inf)


def scan(terrain=flat, boxes=(), base_xy=(0.0, 0.0), yaw=0.0, roll=0.0, pitch=0.0, max_range=10.0,
         noise=0.01, dirs=None, seed=0, base_z=None):
    """boxes: [(이름, (xmin,ymin,zmin), (xmax,ymax,zmax))] world 좌표. 반환: pts_sensor, T_ws, T_wb, 정답 이름 배열, world 점."""
    rng = np.random.default_rng(seed)
    if base_z is None:
        base_z = float(terrain(np.array([base_xy[0]]), np.array([base_xy[1]]))[0]) + BASE_HEIGHT
    T_wb = make_transform(rpy_matrix(roll, pitch, yaw), (base_xy[0], base_xy[1], base_z))
    T_bs = make_transform(rpy_matrix(0.0, MOUNT_PITCH, 0.0), MOUNT_XYZ)
    T_ws = T_wb @ T_bs
    d_s = ray_dirs() if dirs is None else dirs
    d = d_s @ T_ws[:3, :3].T
    o = T_ws[:3, 3]
    dist = _terrain_hit(o, d, terrain, max_range)
    name = np.full(len(d), "ground", object)
    for bname, lo, hi in boxes:
        db = _box_hit(o, d, lo, hi)
        closer = db < dist
        dist = np.where(closer, db, dist)
        name[closer] = bname
    ok = np.isfinite(dist) & (dist <= max_range)
    dist = dist[ok] + rng.normal(0.0, noise, ok.sum())
    pts_s = (d_s[ok] * dist[:, None]).astype(np.float32)
    pts_w = pts_s.astype(np.float64) @ T_ws[:3, :3].T + T_ws[:3, 3]
    return pts_s, T_ws, T_wb, name[ok], pts_w


def world_to_sensor(pts_w, T_ws) -> np.ndarray:
    T = np.linalg.inv(T_ws)
    return (np.asarray(pts_w, np.float64) @ T[:3, :3].T + T[:3, 3]).astype(np.float32)
