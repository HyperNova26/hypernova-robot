# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""실기용 온라인 지면 분리(ROS 없음, numpy만). 한 scan의 점마다 지면·장애물·머리 위(overhang)를 가립니다.

입력은 센서 frame 점과 두 변환(센서 → 중력 정렬 frame, 로봇 몸통 → 같은 frame)입니다. 중력 정렬 frame은 z가 연직 위인
frame(기본 `odom`)이고, 몸통이 걸으며 pitch·roll로 기울어도 높이는 이 frame에서 잽니다.

알고리즘(S-017 오프라인 v2 지면 규칙을 scan 하나, 로봇 중심 격자로 옮긴 것. README "알고리즘")
1. 거리·몸체 상자로 거르고, (선택) voxel로 줄인 뒤 중력 정렬 frame으로 옮깁니다.
2. 로봇 중심 2D 격자(기본 0.2 m 칸)에서 칸마다 낮은 분위(기본 8 %) 높이를 잽니다(S-017 v2와 같은 분위).
3. 로봇은 지면에 서 있으므로 로봇 둘레 칸(seed)의 지면을 "몸통 높이 - 기본 서기 높이"로 두고, Chebyshev 고리 순서로
   바깥으로 키웁니다. 칸의 낮은 높이가 안쪽 이웃 지면과 `max_step + tan(max_slope) x 거리` 안이면 지면 칸이고
   (8° 경사로는 통과, 0.3 m 연석은 막힘), 아니면(박스 위, 연석 위 인도, 차 지붕) 안쪽 지면 높이를 이어받습니다.
   측정이 없는 칸(그림자)도 이어받고, 그 거리만큼 허용 차가 커지되 `max_gap_tolerance`를 넘지 않습니다.
4. 점마다 지면 높이(칸 중심 bilinear)에서 잰 높이(hag)로 나눕니다.
   hag < obstacle_min → 지면, obstacle_min ≤ hag ≤ obstacle_max → 장애물, 그 위 → overhang(버림).
   장애물 점이 `min_obstacle_points`보다 적은 칸의 장애물 점은 SPARSE(버림, 먼지·잡음 한 점 대비)입니다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, fields

import numpy as np

# 점 라벨(uint8)
INVALID = 0     # NaN·거리 밖·몸체 상자 안·격자 밖
GROUND = 1
OBSTACLE = 2
OVERHANG = 3    # obstacle_max_height_m보다 높음(나뭇가지, 처마)
SPARSE = 4      # 장애물 높이대지만 칸에 장애물 점이 min_obstacle_points보다 적음


@dataclass
class Params:
    """단위: 길이 m, 각도 deg. 기본값은 config/ground_seg.yaml과 같아야 합니다(시험이 검사)."""
    cell_m: float = 0.2                 # 지면 격자 칸 크기
    grid_radius_m: float = 8.0          # 로봇 중심 격자 반폭(Chebyshev). 밖의 점은 INVALID
    min_range_m: float = 0.3            # 센서에서 이보다 가까운 점은 버림
    max_range_m: float = 12.0           # 센서에서 이보다 먼 점은 버림
    voxel_m: float = 0.0                # 0이면 끔. 켜면 voxel마다 한 점으로 분류하고 같은 voxel의 점에 라벨을 나눠 줌
    low_quantile: float = 0.08          # 칸 지면 높이로 쓰는 분위(S-017 v2: 8 %)
    base_height_m: float = 0.30         # 몸통(trunk) 원점의 지면 위 높이(v1 기본 자세 약 0.29~0.30 m)
    seed_radius_m: float = 0.5          # 이 반경(Chebyshev) 안 칸의 지면 = 몸통 높이 - base_height_m
    seed_tolerance_m: float = 0.15      # seed 칸에서 잰 높이가 기대값과 이만큼 안이면 잰 값을 씀
    max_step_m: float = 0.06            # 이웃 칸 지면 높이 차 허용(잡음·작은 턱)
    max_slope_deg: float = 21.0         # 이웃 칸 사이 허용 경사(S-017 v2: 21°). 칸 거리에 곱해 허용 차에 더함
    max_gap_tolerance_m: float = 0.25   # 측정이 없는 칸을 건너며 커지는 허용 차의 상한(0.3 m 연석보다 작게)
    obstacle_min_height_m: float = 0.15  # 이 높이(hag) 이상이면 장애물(Notion S-017 0.15 m)
    obstacle_max_height_m: float = 1.0  # 이 높이 초과는 overhang으로 버림(S-009 지도 장애물 0.25~1.0 m의 위 끝)
    min_obstacle_points: int = 2        # 칸(cell_m)마다 장애물 점이 이보다 적으면 SPARSE
    self_box_min: tuple = (-0.50, -0.26, -0.45)  # 몸통 frame 상자(로봇 몸·다리에 맞은 점 버림)
    self_box_max: tuple = (0.36, 0.26, 0.20)

    @classmethod
    def from_dict(cls, d: dict) -> "Params":
        known = {f.name for f in fields(cls)}
        unknown = set(d) - known
        if unknown:
            raise KeyError(f"알 수 없는 파라미터: {sorted(unknown)}")
        p = cls(**{k: (tuple(v) if isinstance(v, list) else v) for k, v in d.items()})
        p.validate()
        return p

    def validate(self) -> None:
        if self.cell_m <= 0 or self.grid_radius_m < 2 * self.cell_m:
            raise ValueError("cell_m > 0, grid_radius_m >= 2 * cell_m 이어야 합니다")
        if not 0.0 <= self.low_quantile <= 1.0:
            raise ValueError("low_quantile은 0..1입니다")
        if not self.obstacle_min_height_m < self.obstacle_max_height_m:
            raise ValueError("obstacle_min_height_m < obstacle_max_height_m 이어야 합니다")
        if len(self.self_box_min) != 3 or len(self.self_box_max) != 3:
            raise ValueError("self_box_min/max는 [x, y, z] 세 값입니다")


@dataclass
class Result:
    labels: np.ndarray          # (N,) uint8, 입력 점 순서
    ground_z: np.ndarray        # (n, n) 칸 중심 지면 높이(중력 정렬 frame z), 로봇 중심 격자
    ground_cell: np.ndarray     # (n, n) bool, 잰 지면으로 받아들인 칸
    origin_xy: np.ndarray       # (2,) 격자 중심(몸통 xy, 중력 정렬 frame)
    hag: np.ndarray             # (N,) 지면 위 높이, INVALID 점은 NaN


def _rings(K: int):
    """Chebyshev 고리 k=1..K마다 (칸 flat index (M,), 안쪽 이웃 flat index (M,3), 유효 (M,3), 거리 배수 (M,3))."""
    n = 2 * K + 1
    a, b = np.meshgrid(np.arange(-K, K + 1), np.arange(-K, K + 1), indexing="ij")   # a: x칸, b: y칸
    ring = np.maximum(abs(a), abs(b))
    out = [None]
    offs = [(da, db) for da in (-1, 0, 1) for db in (-1, 0, 1) if da or db]
    for k in range(1, K + 1):
        ia, ib = np.nonzero(ring == k)
        ca, cb = a[ia, ib], b[ia, ib]
        nb = np.full((len(ia), 3), -1, np.int64)
        dist = np.ones((len(ia), 3))
        cnt = np.zeros(len(ia), np.int64)
        for da, db in offs:
            na, nb_ = ca + da, cb + db
            inward = np.maximum(abs(na), abs(nb_)) == k - 1
            sel = np.nonzero(inward)[0]
            nb[sel, cnt[sel]] = (na[sel] + K) * n + (nb_[sel] + K)
            dist[sel, cnt[sel]] = math.hypot(da, db)
            cnt[sel] += 1
        valid = nb >= 0
        nb[~valid] = 0
        out.append(((ia * n + ib).astype(np.int64), nb, valid, dist))
    return out


def _cell_low(keys: np.ndarray, z: np.ndarray, size: int, q: float):
    """칸마다 z의 q 분위(낮은 쪽, S-017 features.cell_quantile과 같은 정의)와 점 수."""
    count = np.bincount(keys, minlength=size)
    low = np.full(size, np.nan)
    if len(keys) == 0:
        return low, count
    if q <= 0.0:
        low[:] = np.inf
        np.minimum.at(low, keys, z)
        low[count == 0] = np.nan
        return low, count
    zmin = float(z.min())
    span = float(z.max()) - zmin + 1.0
    order = np.argsort(keys * span + (z - zmin))
    start = np.concatenate(([0], np.cumsum(count)[:-1]))
    has = count > 0
    pick = start[has] + ((count[has] - 1) * q).astype(np.int64)
    low[has] = z[order[pick]]
    return low, count


def voxel_representatives(pts: np.ndarray, voxel: float):
    """voxel마다 첫 점의 index (V,)와 점마다 자기 voxel 대표 번호 (N,)."""
    v = np.floor(pts / voxel).astype(np.int64)
    v -= v.min(0)
    dims = v.max(0) + 1
    key = (v[:, 0] * dims[1] + v[:, 1]) * dims[2] + v[:, 2]
    order = np.argsort(key, kind="stable")
    ks = key[order]
    first = np.concatenate(([True], ks[1:] != ks[:-1]))
    rep = order[first]
    inv = np.empty(len(pts), np.int64)
    inv[order] = np.cumsum(first) - 1
    return rep, inv


class GroundSegmenter:
    """scan마다 segment()를 부릅니다. 격자 고리 구조는 한 번만 만듭니다(파라미터가 같으면 재사용)."""

    def __init__(self, params: Params | None = None):
        self.p = params or Params()
        self.p.validate()
        self.K = int(math.ceil(self.p.grid_radius_m / self.p.cell_m))
        self.n = 2 * self.K + 1
        self._rings = _rings(self.K)
        self._seed_k = int(math.floor(self.p.seed_radius_m / self.p.cell_m + 1e-9))
        a, b = np.meshgrid(np.arange(self.n) - self.K, np.arange(self.n) - self.K, indexing="ij")
        self._seed_mask = (np.maximum(abs(a), abs(b)) <= self._seed_k).ravel()

    def segment(self, pts_sensor: np.ndarray, T_gs: np.ndarray, T_gb: np.ndarray) -> Result:
        """pts_sensor (N,3) 센서 frame [m]. T_gs: 센서 → 중력 정렬 frame 4x4. T_gb: 몸통(trunk) → 같은 frame 4x4."""
        p = self.p
        pts_sensor = np.asarray(pts_sensor, np.float32).reshape(-1, 3)
        N = len(pts_sensor)
        labels = np.zeros(N, np.uint8)
        hag_all = np.full(N, np.nan, np.float32)
        T_gs = np.asarray(T_gs, np.float64)
        T_gb = np.asarray(T_gb, np.float64)
        base = T_gb[:3, 3]
        origin = base[:2].copy()

        # 1) 거르기(센서 거리, 몸체 상자). 몸체 상자는 몸통 frame(T_bs = T_gb^-1 T_gs)이고, 센서 가까운 점만 검사합니다.
        r2 = np.einsum("ij,ij->i", pts_sensor, pts_sensor)
        ok = np.isfinite(r2) & (r2 >= p.min_range_m ** 2) & (r2 <= p.max_range_m ** 2)
        T_bs = np.linalg.inv(T_gb) @ T_gs
        lo, hi = np.asarray(p.self_box_min, np.float32), np.asarray(p.self_box_max, np.float32)
        corners = np.array(np.meshgrid(*zip(lo, hi), indexing="ij")).reshape(3, -1).T
        reach = float(np.max(np.linalg.norm(corners - T_bs[:3, 3], axis=1)))   # 센서에서 상자 가장 먼 꼭짓점
        near = np.nonzero(ok & (r2 <= reach ** 2))[0]
        if len(near):
            pb = pts_sensor[near] @ T_bs[:3, :3].T.astype(np.float32) + T_bs[:3, 3].astype(np.float32)
            ok[near[np.all((pb >= lo) & (pb <= hi), axis=1)]] = False
        idx = np.nonzero(ok)[0]
        ps = pts_sensor[idx]

        inv = None
        if p.voxel_m > 0 and len(ps):
            rep, inv = voxel_representatives(ps, p.voxel_m)
            src_idx, ps = idx, ps[rep]

        # 2) 중력 정렬 frame(원점을 몸통 xy로 옮김, float32), 로봇 중심 격자
        t_local = T_gs[:3, 3] - np.array([origin[0], origin[1], 0.0])
        pg = ps @ T_gs[:3, :3].T.astype(np.float32) + t_local.astype(np.float32)
        x, y, z = pg[:, 0], pg[:, 1], pg[:, 2]
        c = p.cell_m
        fx, fy = x * np.float32(1.0 / c) + np.float32(self.K), y * np.float32(1.0 / c) + np.float32(self.K)
        ia = np.rint(fx).astype(np.int64)
        ib = np.rint(fy).astype(np.int64)
        in_grid = (ia >= 0) & (ia < self.n) & (ib >= 0) & (ib < self.n)
        if not in_grid.all():
            sel = np.nonzero(in_grid)[0]
            ia, ib, fx, fy, z = ia[sel], ib[sel], fx[sel], fy[sel], z[sel]
        else:
            sel = slice(None)
        key = ia * self.n + ib
        size = self.n * self.n
        low, count = _cell_low(key, z, size, p.low_quantile)

        # 3) seed와 고리 순서 지면 키우기
        G, gap, ground = self._grow(low, base[2] - p.base_height_m)

        # 4) 점마다 지면 위 높이(칸 중심 bilinear)와 라벨
        hag = np.full(len(ps), np.nan, np.float32)
        lab = np.zeros(len(ps), np.uint8)
        i0 = np.clip(fx.astype(np.int64), 0, self.n - 2)       # fx >= -0.5이라 int 변환이 floor와 같음(음수는 clip)
        j0 = np.clip(fy.astype(np.int64), 0, self.n - 2)
        wx, wy = np.clip(fx - i0, 0, 1), np.clip(fy - j0, 0, 1)
        Gg = G.reshape(self.n, self.n)
        G32 = G.astype(np.float32)
        f = i0 * self.n + j0
        g00, g01, g10, g11 = G32[f], G32[f + 1], G32[f + self.n], G32[f + self.n + 1]
        gz = g00 + wy * (g01 - g00) + wx * ((g10 + wy * (g11 - g10)) - (g00 + wy * (g01 - g00)))
        h = z - gz
        hag[sel] = h
        sub = np.full(len(h), GROUND, np.uint8)
        sub[h >= p.obstacle_min_height_m] = OBSTACLE
        sub[h > p.obstacle_max_height_m] = OVERHANG
        if p.min_obstacle_points > 1:
            obs = sub == OBSTACLE
            n_obs = np.bincount(key[obs], minlength=size)
            sub[obs & (n_obs[key] < p.min_obstacle_points)] = SPARSE
        lab[sel] = sub

        if inv is not None:
            lab, hag, idx = lab[inv], hag[inv], src_idx
        labels[idx] = lab
        hag_all[idx] = hag
        return Result(labels=labels, ground_z=Gg, ground_cell=ground.reshape(self.n, self.n), origin_xy=origin, hag=hag_all)

    def _grow(self, low: np.ndarray, z_seed: float):
        p = self.p
        size = self.n * self.n
        G = np.full(size, np.nan)
        gap = np.zeros(size, np.int64)
        ground = np.zeros(size, bool)
        s = self._seed_mask
        meas = s & np.isfinite(low) & (np.abs(low - z_seed) <= p.seed_tolerance_m)
        G[s] = z_seed
        G[meas] = low[meas]
        ground[meas] = True
        step = p.cell_m * math.tan(math.radians(p.max_slope_deg))
        cap = max(p.max_gap_tolerance_m, p.max_step_m + step * math.sqrt(2))
        for k in range(self._seed_k + 1, self.K + 1):
            cell, nb, valid, dist = self._rings[k]
            Gn, gn = G[nb], gap[nb]
            tol = np.minimum(p.max_step_m + step * dist * (gn + 1), np.where(gn > 0, cap, np.inf))
            h = low[cell]
            ok = valid & (np.abs(h[:, None] - Gn) <= tol)          # NaN(측정 없음)은 False
            acc = ok.any(1)
            gmask = np.where(valid, gn, np.iinfo(np.int64).max)
            best = np.argmin(gmask, 1)
            rows = np.arange(len(cell))
            G[cell] = np.where(acc, h, Gn[rows, best])
            gap[cell] = np.where(acc, 0, gn[rows, best] + 1)
            ground[cell] = acc
        return G, gap, ground


def make_transform(R=None, t=(0.0, 0.0, 0.0)) -> np.ndarray:
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = np.asarray(R, np.float64)
    T[:3, 3] = t
    return T


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """roll·pitch·yaw [rad] → 회전(ZYX, URDF rpy와 같은 정의)."""
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def quat_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = x * x + y * y + z * z + w * w
    s = 2.0 / n if n > 0 else 0.0
    return np.array([[1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
                     [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
                     [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)]])
