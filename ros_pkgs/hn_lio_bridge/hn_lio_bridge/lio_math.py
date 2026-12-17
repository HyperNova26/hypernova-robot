# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""Super-LIO 출력을 Nav2 계약(odom → trunk)으로 바꾸는 계산. ROS 없이 numpy만 씁니다(pytest로 시험).

표기: ``T_a_b``는 frame b의 점을 frame a로 옮기는 4x4 동차 변환(= TF a → b, parent a, child b)입니다.
Super-LIO(Liansheng-Wang/Super-LIO ROS 2 @ f89f48d)의 실제 출력(소스 확인, README "Super-LIO가 실제로 내는 것"):

- ``/lio/odom``: header.frame_id ``world``, child_frame_id 빈 값. pose = T_world_imu(IMU 몸체),
  twist.linear = IMU 원점의 속도를 **world frame**으로 적은 값(ESKF 상태 v), twist.angular = 채우지 않음(0).
- ``/lio/imu/odom``: IMU 주기. twist.angular = 바이어스를 뺀 자이로(IMU frame), twist.linear = world frame 속도.
- ``lio.extrinsic.lidar_imu``: [t(3), R(9)]이고 p_imu = R p_lidar + t. R 9개는 Eigen ``M3(const float*)``로
  읽으므로 **열 우선(column-major)** 입니다. 설정 파일 주석의 "row-major"와 다릅니다(대칭 행렬이면 같음).
"""
from __future__ import annotations

import math
import re
from typing import Iterable, Mapping, Sequence

import numpy as np

# ---------------------------------------------------------------- 회전·변환 기본


def quat_to_matrix(q: Sequence[float]) -> np.ndarray:
    """쿼터니언 (x, y, z, w) → 3x3 회전 행렬. 길이가 0이거나 유한하지 않으면 ValueError."""
    x, y, z, w = (float(v) for v in q)
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if not math.isfinite(n) or n < 1e-9:
        raise ValueError(f"invalid quaternion {q}")
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def matrix_to_quat(R: np.ndarray) -> tuple[float, float, float, float]:
    """3x3 회전 행렬 → 쿼터니언 (x, y, z, w), w ≥ 0."""
    R = np.asarray(R, np.float64)
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x, y, z = 0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if w < 0:
        n = -n
    return x / n, y / n, z / n, w / n


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """R = Rz(yaw) Ry(pitch) Rx(roll), 라디안. tf2_ros static_transform_publisher의 --roll/--pitch/--yaw와 같은 규약."""
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def make_T(R: np.ndarray, t: Iterable[float]) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = np.asarray(R, np.float64)
    T[:3, 3] = np.asarray(list(t), np.float64)
    return T


def pose_to_T(position: Sequence[float], quat_xyzw: Sequence[float]) -> np.ndarray:
    return make_T(quat_to_matrix(quat_xyzw), position)


def invert(T: np.ndarray) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    return make_T(R.T, -R.T @ t)


def so3_log(R: np.ndarray) -> np.ndarray:
    """회전 행렬의 회전 벡터(축 × 각, 라디안)."""
    R = np.asarray(R, np.float64)
    c = max(-1.0, min(1.0, (np.trace(R) - 1.0) / 2.0))
    angle = math.acos(c)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if angle < 1e-6:
        return 0.5 * v
    if math.pi - angle < 1e-4:
        # 180° 근처: 대각 성분으로 축을 구합니다.
        axis = np.sqrt(np.maximum((np.diag(R) + 1.0) / 2.0, 0.0))
        i = int(np.argmax(axis))
        for j in range(3):
            if j != i and (R[i, j] + R[j, i]) < 0:
                axis[j] = -axis[j]
        return axis / np.linalg.norm(axis) * angle
    return v * angle / (2.0 * math.sin(angle))


# ---------------------------------------------------------------- Super-LIO 파라미터


def lidar_imu_extrinsic(values: Sequence[float]) -> np.ndarray:
    """``lio.extrinsic.lidar_imu`` 12개 → T_imu_lidar(p_imu = R p_lidar + t).

    Super-LIO는 R 9개를 Eigen 기본(열 우선)으로 읽습니다(ROSWrapper.cpp ``M3 __R(r_data.data())``).
    Super-LIO가 실제로 쓰는 값과 같아야 하므로 여기서도 열 우선으로 읽습니다.
    """
    v = [float(x) for x in values]
    if len(v) != 12:
        raise ValueError(f"lio.extrinsic.lidar_imu needs 12 values, got {len(v)}")
    R = np.array(v[3:12]).reshape(3, 3, order="F")
    if not np.allclose(R @ R.T, np.eye(3), atol=1e-4) or abs(np.linalg.det(R) - 1.0) > 1e-4:
        raise ValueError(f"lio.extrinsic.lidar_imu rotation is not a rotation matrix: {R.tolist()}")
    return make_T(R, v[:3])


def trunk_from_body(T_trunk_lidar: np.ndarray, T_imu_lidar: np.ndarray) -> np.ndarray:
    """T_trunk_imu = T_trunk_lidar · (T_imu_lidar)⁻¹. LiDAR 장착(TF, description/)과 Super-LIO의 LiDAR-IMU 외부 파라미터를 잇습니다."""
    return T_trunk_lidar @ invert(T_imu_lidar)


def resolve_child(child_frame_id: str, accepted: Iterable[str]) -> bool:
    """Super-LIO는 child_frame_id를 비워 둡니다(= IMU 몸체). 빈 값이나 accepted 안의 이름만 IMU 몸체로 받습니다."""
    return child_frame_id == "" or child_frame_id in set(accepted)


# ---------------------------------------------------------------- odom → trunk


def odom_to_trunk(T_world_imu: np.ndarray, T_trunk_imu: np.ndarray, T_odom_world: np.ndarray | None = None) -> np.ndarray:
    """T_odom_trunk = T_odom_world · T_world_imu · (T_trunk_imu)⁻¹. 이 패키지는 odom ≡ world(T_odom_world = I)로 둡니다."""
    T = T_world_imu @ invert(T_trunk_imu)
    return T if T_odom_world is None else T_odom_world @ T


def trunk_twist(T_world_imu: np.ndarray, T_trunk_imu: np.ndarray, v_imu_world: Sequence[float],
                w_imu_body: Sequence[float]) -> tuple[np.ndarray, np.ndarray]:
    """trunk 원점의 속도를 trunk frame으로(nav_msgs/Odometry twist는 child frame 기준).

    v_imu_world: IMU 원점 속도, world frame(Super-LIO /lio/odom twist.linear).
    w_imu_body:  각속도, IMU frame(/lio/imu/odom twist.angular 또는 자세 차분).
    v_trunk = v_imu + ω × (p_trunk − p_imu)를 world에서 계산한 뒤 trunk frame으로 돌립니다.
    """
    R_wi = T_world_imu[:3, :3]
    T_imu_trunk = invert(T_trunk_imu)
    R_wt = R_wi @ T_imu_trunk[:3, :3]
    w_world = R_wi @ np.asarray(w_imu_body, np.float64)
    lever_world = R_wi @ T_imu_trunk[:3, 3]  # p_trunk − p_imu, world frame
    v_world = np.asarray(v_imu_world, np.float64) + np.cross(w_world, lever_world)
    return R_wt.T @ v_world, R_wt.T @ w_world


def angular_from_poses(R_prev: np.ndarray, R_cur: np.ndarray, dt: float) -> np.ndarray | None:
    """이웃한 두 자세로 몸체 frame 각속도를 구합니다(ω_body = log(R_prevᵀ R_cur) / dt). dt가 0 이하면 None."""
    if not (dt > 0.0) or not math.isfinite(dt):
        return None
    return so3_log(np.asarray(R_prev).T @ np.asarray(R_cur)) / dt


# ---------------------------------------------------------------- 초기 정합(pair360_map → odom)

_ENV_KEYS = ("START_X", "START_Y", "START_Z", "START_ROLL", "START_PITCH", "START_YAW")


def parse_registration_env(text: str) -> dict[str, float]:
    """replay/registration/*_superlio.env(START_X=… 줄)를 읽어 x, y, z, roll, pitch, yaw(m, rad)로 돌려줍니다.

    run_bag_superlio.sh가 pair360_map → world 정적 TF로 쓰는 값과 같습니다. 빠진 키는 0입니다.
    """
    out = dict.fromkeys(("x", "y", "z", "roll", "pitch", "yaw"), 0.0)
    for line in text.splitlines():
        m = re.match(r"\s*(?:export\s+)?(START_[A-Z]+)\s*=\s*([-+0-9.eE]+)\s*(?:#.*)?$", line)
        if m and m.group(1) in _ENV_KEYS:
            out[m.group(1)[6:].lower()] = float(m.group(2))
    return out


def registration_T(reg: Mapping[str, float]) -> np.ndarray:
    return make_T(rpy_to_matrix(reg["roll"], reg["pitch"], reg["yaw"]), (reg["x"], reg["y"], reg["z"]))


# ---------------------------------------------------------------- 누적 지도


class VoxelMap:
    """등록된 scan(odom frame)을 voxel마다 첫 점 하나만 남겨 쌓습니다. Super-LIO(f89f48d)는 누적 지도 토픽을 내지 않습니다."""

    _BITS = 21
    _OFF = 1 << (_BITS - 1)

    def __init__(self, voxel: float, max_points: int):
        if voxel <= 0:
            raise ValueError("voxel must be > 0")
        self.voxel = float(voxel)
        self.max_points = int(max_points)
        self._keys: set[int] = set()
        self._chunks: list[np.ndarray] = []
        self._n = 0
        self.full = False

    def __len__(self) -> int:
        return self._n

    def _pack(self, pts: np.ndarray) -> np.ndarray:
        idx = np.floor(pts / self.voxel).astype(np.int64) + self._OFF
        mask = (1 << self._BITS) - 1
        if (idx < 0).any() or (idx > mask).any():
            raise ValueError("point outside voxel key range")
        return (idx[:, 0] << (2 * self._BITS)) | (idx[:, 1] << self._BITS) | idx[:, 2]

    def insert(self, pts: np.ndarray) -> int:
        """새로 들어간 점 개수를 돌려줍니다. 유한하지 않은 점은 버리고, max_points에 닿으면 더 넣지 않습니다."""
        pts = np.asarray(pts, np.float64).reshape(-1, 3)
        pts = pts[np.isfinite(pts).all(axis=1)]
        if not len(pts) or self.full:
            return 0
        keys = self._pack(pts)
        keys, first = np.unique(keys, return_index=True)
        new = np.fromiter((k not in self._keys for k in keys.tolist()), bool, len(keys))
        keys, first = keys[new], first[new]
        room = self.max_points - self._n
        if len(keys) > room:
            keys, first = keys[:room], first[:room]
            self.full = True
        if not len(keys):
            return 0
        self._keys.update(keys.tolist())
        self._chunks.append(pts[first].astype(np.float32))
        self._n += len(keys)
        if len(self._chunks) > 64:
            self._chunks = [np.concatenate(self._chunks)]
        return len(keys)

    def points(self) -> np.ndarray:
        if not self._chunks:
            return np.zeros((0, 3), np.float32)
        if len(self._chunks) > 1:
            self._chunks = [np.concatenate(self._chunks)]
        return self._chunks[0]

    def clear(self) -> None:
        self._keys.clear()
        self._chunks.clear()
        self._n = 0
        self.full = False


def transform_points(T: np.ndarray, pts: np.ndarray) -> np.ndarray:
    pts = np.asarray(pts)
    return (pts.astype(np.float64) @ T[:3, :3].T + T[:3, 3]).astype(np.float32)
