# SPDX-License-Identifier: Apache-2.0
"""Nav2용 시뮬레이터 LiDAR 점군(G-009). ROS 없이 numpy와 시뮬레이터 API(MuJoCo, Isaac Sim PhysX)만 씁니다.

정책의 LiDAR 기억(lidar_memory.py)은 학습과 같이 지면에만 맞지만, Nav2에 줄 점군은 장애물·나무·박스에도 맞아야 합니다.
센서 설정은 정책과 같은 ML-X 120(G-012, yaml의 height_scan.lidar_memory.sensor: 장착 위치, 시야 120° x 35°, 가로 2°,
세로 15채널, 6 m)이고, 가로 간격·채널 수·최대 거리만 바꿀 수 있습니다.

점마다 지면인지 장애물인지를 시뮬레이터 정답으로 나눕니다(지면 hfield에 먼저 맞으면 지면). 실기에서는 지면 분리를
따로 해야 합니다(S-013). Isaac Lab은 env의 MultiMeshRayCaster(`nav_lidar`, demo_task_cfg.py)가 같은 일을 하고,
Isaac Sim은 PhysX scene query(IsaacSimNavLidar)로 장면의 충돌체에 쏩니다.
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from lidar_memory import HeightfieldRaycaster, lidar_mount_from_urdf
from policy_io import PolicyIO, PolicyIOError

OBSTACLE_MARGIN_M = 0.02   # 지면보다 이만큼 이상 가까이 맞은 점을 장애물로 봅니다(같은 격자의 이동 금지 hfield는 지면보다 최대 7.5 cm 아래)


def nav_lidar_pattern(io: PolicyIO, h_res_deg: float = 0.0, channels: int = 0, max_range_m: float = 0.0) -> dict:
    """정책 LiDAR 설정(yaml)에서 Nav2용 점군 설정을 만듭니다. 0은 yaml 값 그대로."""
    if io.lidar is None:
        raise PolicyIOError("이 yaml에는 LiDAR 설정(height_scan.lidar_memory.sensor)이 없습니다")
    lid = io.lidar
    return {"frame": lid["frame"], "h_fov_deg": lid["h_fov_deg"], "v_fov_deg": lid["v_fov_deg"],
            "h_res_deg": float(h_res_deg or lid["h_res_deg"]), "channels": int(channels or lid["channels"]),
            "max_distance_m": float(max_range_m or lid["max_distance_m"]), "scan_period_s": lid["scan_period_s"]}


def pattern_directions(p: dict) -> np.ndarray:
    """Isaac Lab LidarPatternCfg와 같은 순서의 광선 방향(센서 frame, (R, 3)). policy_io.lidar_ray_directions와 같은 식입니다."""
    lo, hi = p["h_fov_deg"]
    v = np.deg2rad(np.linspace(*p["v_fov_deg"], p["channels"]))
    h = np.linspace(lo, hi, int(np.ceil((hi - lo) / p["h_res_deg"])) + 1)
    if abs(abs(lo - hi) - 360.0) < 1e-6:
        h = h[:-1]
    vv, hh = np.meshgrid(v, np.deg2rad(h), indexing="ij")
    return np.stack([np.cos(vv) * np.cos(hh), np.cos(vv) * np.sin(hh), np.sin(vv)], -1).reshape(-1, 3)


def _mount_pose(mount_pos, mount_rot, root_pos, root_rot):
    """몸통 world 위치·회전(몸체 → world)에서 센서 world 위치와 회전(센서 → world)."""
    R = np.asarray(root_rot, np.float64).reshape(3, 3)
    return np.asarray(root_pos, np.float64) + R @ mount_pos, R @ mount_rot


class MujocoNavLidar:
    """MuJoCo 장면에서 Nav2용 점군을 만듭니다.

    - 지면: geom group 0의 hfield(numpy 교차, lidar_memory.HeightfieldRaycaster)
    - 이동 금지: geom group 4의 hfield(같은 방법)
    - 나무·박스: geom group 2의 기본 도형(mj_multiRay). 로봇 충돌체(group 1, 3)와 수관(group 3, 충돌 없음)은 맞지 않습니다.
    scan(몸통 위치, 몸통 회전)은 (센서 frame 점 (N, 3) float32, 장애물 여부 (N,) bool)를 돌려줍니다. 안 맞은 광선은 뺍니다.
    """

    def __init__(self, io: PolicyIO, urdf: str | Path, model, data, pattern: dict,
                 ground_group: int = 0, nogo_group: int = 4, prim_group: int = 2):
        import mujoco

        self._mj, self.model, self.data = mujoco, model, data
        self.mount_pos, self.mount_rot = lidar_mount_from_urdf(urdf, io.root_link, pattern["frame"])
        self.dirs = pattern_directions(pattern)
        self.max_dist = pattern["max_distance_m"]
        self.ground = HeightfieldRaycaster.from_mujoco(model, data, group=ground_group)
        has = lambda grp: any(int(model.geom_group[g]) == grp for g in range(model.ngeom))  # noqa: E731
        self.nogo = HeightfieldRaycaster.from_mujoco(model, data, group=nogo_group) if has(nogo_group) else None
        self.prim_mask = np.zeros(6, np.uint8)
        self.prim_mask[prim_group] = 1
        self._geomid = np.zeros(len(self.dirs), np.int32)
        self._dist = np.zeros(len(self.dirs))

    def pose(self, root_pos, root_rot):
        return _mount_pose(self.mount_pos, self.mount_rot, root_pos, root_rot)

    def scan(self, root_pos, root_rot):
        p, R = self.pose(root_pos, root_rot)
        d = self.dirs @ R.T
        dist = lambda hits: np.where(np.isfinite(hits).all(1), np.linalg.norm(hits - p, axis=1), np.inf)  # noqa: E731
        d_ground = dist(self.ground.cast(p, d, self.max_dist))
        d_all = d_ground.copy()
        if self.nogo is not None:
            d_all = np.minimum(d_all, dist(self.nogo.cast(p, d, self.max_dist)))
        self._mj.mj_multiRay(self.model, self.data, p, d.reshape(-1).copy(), self.prim_mask, 1, -1,
                             self._geomid, self._dist, None, len(d), self.max_dist)
        d_prim = np.where((self._dist >= 0) & (self._dist <= self.max_dist), self._dist, np.inf)
        d_all = np.minimum(d_all, d_prim)
        ok = np.isfinite(d_all)
        obstacle = ok & (d_all < d_ground - OBSTACLE_MARGIN_M)
        pts_sensor = (self.dirs[ok] * d_all[ok, None])        # 센서 frame에서 방향 x 거리
        return pts_sensor.astype(np.float32), obstacle[ok]


class IsaacSimNavLidar:
    """Isaac Sim 장면에서 Nav2용 점군을 만듭니다. PhysX scene query(raycast_all)로 장면의 모든 충돌체에 쏘고,
    로봇(robot_path 아래) 충돌체는 뺍니다(MuJoCo·Isaac Lab 점군도 로봇에는 맞지 않음). 처음 맞은 충돌체가 지면(ground_paths)이면 지면,
    아니면 장애물입니다(맵 v3: 이동 금지 /World/Nogo, 나무 /World/Trees, 박스 /World/NavBoxes).
    광선 915개(ML-X 120 설정)에 약 6 ms입니다(CPU PhysX, 2026-12-01). scan()의 반환은 MujocoNavLidar와 같습니다.
    """

    def __init__(self, io: PolicyIO, urdf: str | Path, pattern: dict, robot_path: str = "/World/Robot",
                 ground_paths: tuple[str, ...] = ("/World/PAIR360Ground",)):
        from omni.physx import get_physx_scene_query_interface

        self._sqi = get_physx_scene_query_interface()
        self.mount_pos, self.mount_rot = lidar_mount_from_urdf(urdf, io.root_link, pattern["frame"])
        self.dirs = pattern_directions(pattern)
        self.max_dist = pattern["max_distance_m"]
        self.robot_path = robot_path.rstrip("/")
        self.ground_paths = tuple(ground_paths)

    def pose(self, root_pos, root_rot):
        return _mount_pose(self.mount_pos, self.mount_rot, root_pos, root_rot)

    def _is_robot(self, path: str) -> bool:
        return path == self.robot_path or path.startswith(self.robot_path + "/")

    def scan(self, root_pos, root_rot):
        p, R = self.pose(root_pos, root_rot)
        origin = tuple(float(v) for v in p)
        dist = np.full(len(self.dirs), np.inf)
        ground = np.zeros(len(self.dirs), bool)
        for i, di in enumerate(self.dirs @ R.T):
            best = [math.inf, False]

            def report(hit, best=best):
                if hit.distance < best[0] and not self._is_robot(hit.collision):
                    best[0], best[1] = hit.distance, hit.collision.startswith(self.ground_paths)
                return True                                    # 다음 맞은 것도 받음(로봇 뒤의 지면·장애물)

            self._sqi.raycast_all(origin, (float(di[0]), float(di[1]), float(di[2])), self.max_dist, report)
            dist[i], ground[i] = best
        ok = np.isfinite(dist)
        return (self.dirs[ok] * dist[ok, None]).astype(np.float32), ~ground[ok]


def yaw_quat_wxyz(yaw: float) -> tuple[float, float, float, float]:
    return (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))


def parse_boxes(spec: str | None) -> list[tuple[float, float, float, float, float, float]]:
    """'x,y,sx,sy,sz[,yaw_deg];...' → [(x, y, sx, sy, sz, yaw_rad)]. 크기는 전체 길이 [m], 박스 바닥은 그 자리 지면에 둡니다."""
    out = []
    for item in (spec or "").replace(" ", "").split(";"):
        if not item:
            continue
        v = [float(s) for s in item.split(",")]
        if len(v) not in (5, 6) or min(v[2:5]) <= 0:
            raise ValueError(f"박스 '{item}'는 x,y,sx,sy,sz[,yaw_deg] 형식이고 크기는 양수여야 합니다")
        out.append((v[0], v[1], v[2], v[3], v[4], math.radians(v[5]) if len(v) == 6 else 0.0))
    return out
