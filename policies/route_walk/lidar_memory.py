# SPDX-License-Identifier: Apache-2.0
"""LiDAR 기억 height map(policy_io schema 2, height_scan.method = lidar_memory)의 numpy 구현과 시뮬레이터용 LiDAR 광선 계산.

학습 쪽 구현은 policies/common/heightmap.py의 lidar_memory_height_scan(torch, Isaac Lab ObsTerm)입니다. 여기서는 같은 규칙을
env 하나에 대해 numpy로 다시 씁니다. torch·Isaac Lab 없이 돌아가므로 MuJoCo·Isaac Sim 재생기와 실기 러너가 같은 코드를 씁니다.

    LiDAR scan(scan_period_s마다) → 칸마다 가장 높은 점을 world 좌표로 기억(최근 memory_s 초)
    → 매 정책 스텝 지금 몸통 기준 grid로 옮김(칸마다 가장 최근 scan 값)
    → 기억에 없는 칸은 발끝 평면으로 채움

규칙은 학습 구현과 같습니다. scan 시각은 정책 스텝 번호 k로 정합니다(tick = int(k * policy_dt / scan_period_s)). tick이 바뀐
스텝에서만 scan을 넣고, 칸 중심의 world xy와 그 칸의 최고 z를 기억합니다. reset()은 기억과 발 높이 기록만 비우고 스텝 번호는
이어 갑니다(학습 env의 common_step_counter와 같음).

시뮬레이터에서 광선이 맞는 대상은 학습과 같이 지면뿐입니다(hit_targets: terrain, 로봇 자신·장애물 가림 없음).
MuJoCo의 hfield 광선 함수(mj_ray/mj_multiRay)는 긴 경사 광선에서 매우 느려서(맵 v3, 915개에 약 2.2 s), 지면 hfield 꼭짓점
격자와 삼각분할(대각선)로 광선 교차를 직접 계산하는 HeightfieldRaycaster를 둡니다. 면이 꼭짓점 사이에서 선형이라 격자선·대각선을
지나는 매개변수들에서 높이 차를 재면 그 사이는 정확히 선형이므로, 첫 부호 변화 구간에서 정확한 교차점을 얻습니다.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from policy_io import PolicyIO, PolicyIOError


# ------------------------------------------------------------------------------------------------ 장착 위치
def _rpy_matrix(r: float, p: float, y: float) -> np.ndarray:
    """URDF rpy(고정축 x→y→z) 회전 행렬 = Rz(y) Ry(p) Rx(r)."""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def lidar_mount_from_urdf(urdf: str | Path, parent: str, child: str) -> tuple[np.ndarray, np.ndarray]:
    """URDF에서 parent link 기준 child link의 고정 위치 [m]와 회전 행렬(child → parent)을 읽습니다.
    child가 parent에 고정 관절로 바로 붙어 있어야 합니다(v1: trunk → front_lidar)."""
    root = ET.parse(str(urdf)).getroot()
    for j in root.iter("joint"):
        if j.find("parent").get("link") == parent and j.find("child").get("link") == child:
            if j.get("type") != "fixed":
                raise PolicyIOError(f"{parent} → {child} 관절이 고정 관절이 아닙니다({j.get('type')})")
            o = j.find("origin")
            xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
            rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
            return np.array(xyz), _rpy_matrix(*rpy)
    raise PolicyIOError(f"URDF {urdf}에 {parent} → {child} 고정 관절이 없습니다")


# ------------------------------------------------------------------------------------------------ 지면 광선
class HeightField:
    """꼭짓점 높이 격자. z[행(y), 열(x)] = 세계 높이 [m]. 꼭짓점 (열 i, 행 j)의 위치는 (vx0 + i*res, vy0 + j*res).
    셀 삼각분할 diag 'A': (i,j)-(i+1,j+1) 대각선, 'B': (i+1,j)-(i,j+1) 대각선(tools/map/hfield_scene_import.py와 같은 규약)."""

    def __init__(self, z, vx0: float, vy0: float, res: float, diag: str):
        if diag not in ("A", "B"):
            raise PolicyIOError(f"hfield 대각선 {diag!r}는 A 또는 B여야 합니다")
        self.z = np.asarray(z, np.float64)
        self.vx0, self.vy0, self.res, self.diag = float(vx0), float(vy0), float(res), diag
        self.nrow, self.ncol = self.z.shape
        self.x1 = self.vx0 + (self.ncol - 1) * self.res
        self.y1 = self.vy0 + (self.nrow - 1) * self.res

    def surface(self, gx: np.ndarray, gy: np.ndarray) -> np.ndarray:
        """격자 단위 좌표 (gx, gy)(= (x - vx0)/res)의 지면 높이. 격자 밖은 nan."""
        out = np.full(gx.shape, np.nan)
        ok = (gx >= 0) & (gx <= self.ncol - 1) & (gy >= 0) & (gy <= self.nrow - 1)
        x, y = gx[ok], gy[ok]
        i = np.minimum(np.floor(x).astype(np.int64), self.ncol - 2)
        j = np.minimum(np.floor(y).astype(np.int64), self.nrow - 2)
        u, v = x - i, y - j
        z = self.z
        z00, z10, z01, z11 = z[j, i], z[j, i + 1], z[j + 1, i], z[j + 1, i + 1]
        if self.diag == "A":
            out[ok] = np.where(u >= v, z00 + u * (z10 - z00) + v * (z11 - z10), z00 + u * (z11 - z01) + v * (z01 - z00))
        else:
            out[ok] = np.where(u + v <= 1, z00 + u * (z10 - z00) + v * (z01 - z00),
                               z11 + (1 - u) * (z01 - z11) + (1 - v) * (z10 - z11))
        return out


def _crossings(a0: np.ndarray, slope: np.ndarray, length: float) -> np.ndarray:
    """a(t) = a0 + slope*t가 정수를 지나는 t (0 < t < length), (R, M). 없는 자리는 length."""
    m_max = int(math.ceil(length * float(np.max(np.abs(slope), initial=0.0)))) + 1
    m = np.arange(m_max)
    with np.errstate(divide="ignore", invalid="ignore"):
        k = np.where(slope[:, None] > 0, np.floor(a0)[:, None] + 1 + m, np.ceil(a0)[:, None] - 1 - m)
        t = (k - a0[:, None]) / slope[:, None]
    t[~np.isfinite(t) | (t <= 0) | (t >= length)] = length
    return t


class HeightfieldRaycaster:
    """지면 hfield 여러 장에 대한 광선 교차(numpy). cast()는 첫 교차점(world, (R, 3))을, 안 맞으면 inf를 돌려줍니다."""

    def __init__(self, fields: list[HeightField]):
        if not fields:
            raise PolicyIOError("광선을 맞힐 지면 hfield가 없습니다")
        self.fields = fields

    @classmethod
    def from_ground_grid(cls, path: str | Path) -> "HeightfieldRaycaster":
        """tools/map/hfield_scene_import.py가 쓴 ground_grid.npz(z, vertex_x0, vertex_y0, res, diagonal)."""
        g = np.load(path)
        need = {"z", "vertex_x0", "vertex_y0", "res", "diagonal"}
        if not need <= set(g.files):
            raise PolicyIOError(f"{path}에 {sorted(need - set(g.files))}가 없습니다(LiDAR 광선에는 hfield_scene_import.py가 만든 격자가 필요합니다)")
        return cls([HeightField(g["z"], float(g["vertex_x0"]), float(g["vertex_y0"]), float(g["res"]), str(g["diagonal"]))])

    @classmethod
    def from_mujoco(cls, model, data, group: int = 0, diag: str = "A") -> "HeightfieldRaycaster":
        """MuJoCo 모델의 geom group `group` hfield들(회전 없음). 그 group에 hfield가 아닌 geom이 있으면 오류입니다.
        대각선은 MuJoCo 3.12에서 확인한 A(hfield_scene_import.py의 detect_diagonal 결과)입니다."""
        import mujoco

        fields = []
        for g in range(model.ngeom):
            if model.geom_group[g] != group:
                continue
            if model.geom_type[g] != mujoco.mjtGeom.mjGEOM_HFIELD:
                raise PolicyIOError(f"지면 group {group}에 hfield가 아닌 geom({mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g)})이 있습니다")
            if np.abs(data.geom_xmat[g] - np.eye(3).ravel()).max() > 1e-9:
                raise PolicyIOError("회전된 hfield geom은 지원하지 않습니다")
            h = model.geom_dataid[g]
            nrow, ncol, adr = int(model.hfield_nrow[h]), int(model.hfield_ncol[h]), int(model.hfield_adr[h])
            size, pos = model.hfield_size[h], data.geom_xpos[g]
            res_x, res_y = 2 * size[0] / (ncol - 1), 2 * size[1] / (nrow - 1)
            if abs(res_x - res_y) > 1e-9:
                raise PolicyIOError("hfield 격자 간격이 x, y에서 다릅니다")
            z = pos[2] + np.asarray(model.hfield_data[adr:adr + nrow * ncol], np.float64).reshape(nrow, ncol) * size[2]
            fields.append(HeightField(z, pos[0] - size[0], pos[1] - size[1], res_x, diag))
        return cls(fields)

    def cast(self, origin, dirs, max_dist: float) -> np.ndarray:
        o = np.asarray(origin, np.float64).reshape(3)
        d = np.asarray(dirs, np.float64).reshape(-1, 3)
        best = np.full(len(d), np.inf)
        lo = np.minimum(o[:2], o[:2] + d[:, :2].min(0) * max_dist) - 1e-9
        hi = np.maximum(o[:2], o[:2] + d[:, :2].max(0) * max_dist) + 1e-9
        for f in self.fields:
            if hi[0] < f.vx0 or lo[0] > f.x1 or hi[1] < f.vy0 or lo[1] > f.y1:
                continue
            best = np.minimum(best, self._cast_one(f, o, d, max_dist))
        hit = np.full_like(d, np.inf)
        ok = np.isfinite(best)
        hit[ok] = o + d[ok] * best[ok, None]
        return hit

    @staticmethod
    def _cast_one(f: HeightField, o, d, length: float) -> np.ndarray:
        ax0, ay0 = (o[0] - f.vx0) / f.res, (o[1] - f.vy0) / f.res
        sx, sy = d[:, 0] / f.res, d[:, 1] / f.res
        r = len(d)
        c0, sc = (ax0 - ay0, sx - sy) if f.diag == "A" else (ax0 + ay0, sx + sy)
        t = np.concatenate([np.zeros((r, 1)), np.full((r, 1), length),
                            _crossings(np.full(r, ax0), sx, length), _crossings(np.full(r, ay0), sy, length),
                            _crossings(np.full(r, c0), sc, length)], 1)
        t.sort(1)
        fz = o[2] + d[:, 2:3] * t - f.surface(ax0 + sx[:, None] * t, ay0 + sy[:, None] * t)   # 광선 높이 - 지면 높이
        f0, f1 = fz[:, :-1], fz[:, 1:]
        cross = np.isfinite(f0) & np.isfinite(f1) & (((f0 > 0) & (f1 <= 0)) | ((f0 < 0) & (f1 >= 0)) | (f0 == 0))
        has = cross.any(1)
        k = cross.argmax(1)
        rows = np.arange(r)
        a, b, ta, tb = f0[rows, k], f1[rows, k], t[rows, k], t[rows, k + 1]
        with np.errstate(divide="ignore", invalid="ignore"):
            th = np.where(a == b, ta, ta + a / (a - b) * (tb - ta))
        return np.where(has, th, np.inf)


class LidarSensor:
    """몸통(root link)에 고정된 LiDAR. scan(몸통 위치, 몸통 회전 행렬)이 지면에 맞은 점(world, (R, 3), 안 맞으면 inf)을 돌려줍니다.
    광선은 몸통 자세를 그대로 따릅니다(ray_alignment base). 시작점은 센서 원점입니다."""

    def __init__(self, io: PolicyIO, urdf: str | Path, raycaster: HeightfieldRaycaster):
        self.mount_pos, self.mount_rot = lidar_mount_from_urdf(urdf, io.root_link, io.lidar["frame"])
        self.dirs = io.lidar_ray_directions()
        self.max_dist = io.lidar["max_distance_m"]
        self.raycaster = raycaster

    def pose(self, root_pos, root_rot) -> tuple[np.ndarray, np.ndarray]:
        R = np.asarray(root_rot, np.float64).reshape(3, 3)
        return np.asarray(root_pos, np.float64) + R @ self.mount_pos, R @ self.mount_rot

    def scan(self, root_pos, root_rot) -> np.ndarray:
        p, R = self.pose(root_pos, root_rot)
        return self.raycaster.cast(p, self.dirs @ R.T, self.max_dist)


# ------------------------------------------------------------------------------------------------ 기억 height map
class LidarMemoryHeightMap:
    """policies/common/heightmap.py의 lidar_memory_height_scan을 env 하나에 대해 numpy로 옮긴 것.
    update()는 칸마다의 지면 높이 z(nx*ny,)를 돌려주고, 이 값을 상태 dict의 height_scan에 넣으면 PolicyIO.build_obs가
    base_z - z - offset을 계산합니다."""

    def __init__(self, io: PolicyIO):
        if io.lidar is None:
            raise PolicyIOError("이 yaml은 LiDAR 기억 height map을 쓰지 않습니다(height_scan.method)")
        lid = io.lidar
        self.res = io.hs_res
        self.nx, self.ny = io.hs_shape
        self.cell_xy = io.height_scan_offsets().astype(np.float64)       # (C, 2), 몸통 yaw frame, grid 중심 offset 포함
        self.C = len(self.cell_xy)
        self.x_min, self.y_min = float(self.cell_xy[:, 0].min()), float(self.cell_xy[:, 1].min())
        self.policy_dt = io.policy_dt
        self.scan_period = lid["scan_period_s"]
        self.S = max(1, round(lid["memory_s"] / self.scan_period))
        self.W = max(1, round(lid["foot_window_s"] / io.policy_dt))
        self.foot_radius = lid["foot_radius_m"]
        self.n_feet = len(io.foot_links)
        self.mem_xyz = np.zeros((self.S, self.C, 3))
        self.mem_valid = np.zeros((self.S, self.C), bool)
        self.mem_stamp = np.full(self.S, -1, np.int64)
        self.scan_count = 0
        self.last_scan_tick = -1
        self.step_count = 0
        self.foot_z = np.full((self.W, self.n_feet), np.inf)
        self.foot_k = 0
        self.last_source = np.zeros(self.C, np.int64)    # 확인용: 0 = 발끝 평면, 1 = 기억, 2 = 이번 scan

    def reset(self) -> None:
        self.mem_valid[:] = False
        self.mem_stamp[:] = -1
        self.foot_z[:] = np.inf

    @staticmethod
    def _to_local(xy, base_xy, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        d = np.asarray(xy, np.float64) - base_xy
        return np.stack([c * d[..., 0] + s * d[..., 1], -s * d[..., 0] + c * d[..., 1]], -1)

    @staticmethod
    def _to_world(xy, base_xy, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        return np.stack([c * xy[..., 0] - s * xy[..., 1], s * xy[..., 0] + c * xy[..., 1]], -1) + base_xy

    def _cells(self, local):
        ix = np.floor((local[..., 0] - self.x_min) / self.res + 0.5).astype(np.int64)
        iy = np.floor((local[..., 1] - self.y_min) / self.res + 0.5).astype(np.int64)
        inside = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        return np.clip(iy * self.nx + ix, 0, self.C - 1), inside

    def _foot_plane(self, base_xy, yaw, feet_w) -> np.ndarray:
        self.foot_z[self.foot_k % self.W] = feet_w[:, 2]
        self.foot_k += 1
        zlow = self.foot_z.min(0) - self.foot_radius
        fl = self._to_local(feet_w[:, :2], base_xy, yaw)
        A = np.concatenate([np.ones((len(fl), 1)), fl], 1)
        coef = np.linalg.solve(A.T @ A + 1e-6 * np.eye(3), A.T @ zlow)
        return coef[0] + coef[1] * self.cell_xy[:, 0] + coef[2] * self.cell_xy[:, 1]

    def _scan_points(self, hits, base_xy, yaw):
        hits = np.asarray(hits, np.float64).reshape(-1, 3)
        ok = np.isfinite(hits).all(1)
        cell, inside = self._cells(self._to_local(np.where(ok[:, None], hits, 0.0)[:, :2], base_xy, yaw))
        ok &= inside
        zmax = np.full(self.C, -np.inf)
        np.maximum.at(zmax, cell[ok], hits[ok, 2])
        valid = np.isfinite(zmax)
        xyz = np.concatenate([self._to_world(self.cell_xy, base_xy, yaw), np.where(valid, zmax, 0.0)[:, None]], 1)
        return xyz, valid

    def update(self, base_xy, yaw: float, feet_w, scan) -> np.ndarray:
        """base_xy: 몸통 원점 (x, y), yaw: 몸통 yaw [rad], feet_w: 발 link 원점 (n_feet, 3) world,
        scan: 인자 없는 함수. scan 시각일 때만 불러 지면에 맞은 LiDAR 점 (R, 3)(안 맞으면 inf)을 받습니다."""
        base_xy = np.asarray(base_xy, np.float64).reshape(2)
        feet_w = np.asarray(feet_w, np.float64).reshape(self.n_feet, 3)
        plane_z = self._foot_plane(base_xy, yaw, feet_w)

        tick = int(self.step_count * self.policy_dt / self.scan_period + 1e-6)
        self.step_count += 1
        if tick != self.last_scan_tick:
            self.last_scan_tick = tick
            xyz, valid = self._scan_points(scan(), base_xy, yaw)
            slot = self.scan_count % self.S
            self.mem_xyz[slot], self.mem_valid[slot], self.mem_stamp[slot] = xyz, valid, self.scan_count
            self.scan_count += 1

        pts = self.mem_xyz.reshape(-1, 3)
        cell, inside = self._cells(self._to_local(pts[:, :2], base_xy, yaw))
        stamp = np.repeat(self.mem_stamp, self.C)
        ok = self.mem_valid.ravel() & (stamp >= 0) & inside
        best = np.full(self.C, -1, np.int64)
        np.maximum.at(best, cell[ok], stamp[ok])
        pick = ok & (stamp == best[cell])
        mem_z = np.full(self.C, -np.inf)
        np.maximum.at(mem_z, cell[pick], pts[pick, 2])
        have = np.isfinite(mem_z)
        self.last_source = np.where(have, np.where(best == self.scan_count - 1, 2, 1), 0)
        return np.where(have, mem_z, plane_z)
