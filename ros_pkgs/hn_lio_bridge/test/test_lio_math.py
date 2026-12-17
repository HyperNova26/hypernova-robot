# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""lio_math(ROS 없이 numpy만)의 frame 합성, twist 변환, 빈 child 처리, 정합 파일 읽기, 누적 지도."""
import math
from pathlib import Path

import numpy as np
import pytest

from hn_lio_bridge import lio_math as lm

REPO = Path(__file__).resolve().parents[3]
RNG = np.random.default_rng(7)


def random_T():
    q = RNG.normal(size=4)
    return lm.pose_to_T(RNG.normal(size=3), q)


def test_quat_roundtrip():
    for _ in range(50):
        R = random_T()[:3, :3]
        assert np.allclose(lm.quat_to_matrix(lm.matrix_to_quat(R)), R, atol=1e-9)
    with pytest.raises(ValueError):
        lm.quat_to_matrix((0, 0, 0, 0))


def test_rpy_matches_static_transform_publisher_convention():
    # Rz(yaw) Ry(pitch) Rx(roll): x축이 yaw만큼 돎, roll은 x축 둘레
    R = lm.rpy_to_matrix(0.0, 0.0, math.pi / 2)
    assert np.allclose(R @ [1, 0, 0], [0, 1, 0])
    R = lm.rpy_to_matrix(math.pi, 0.0, 0.0)
    assert np.allclose(R, np.diag([1, -1, -1]))
    r, p, y = 0.3, -0.2, 1.1
    Rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    Ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    Rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    assert np.allclose(lm.rpy_to_matrix(r, p, y), Rz @ Ry @ Rx)


def test_lidar_imu_is_read_column_major_like_eigen():
    # Super-LIO: M3 __R(r_data.data()) → Eigen 열 우선. yaml에 행 우선으로 Rz(90°)를 적으면 실제로는 Rz(-90°)가 됩니다.
    rz90_rowmajor = [0, -1, 0, 1, 0, 0, 0, 0, 1]
    T = lm.lidar_imu_extrinsic([0.1, 0.2, 0.3] + rz90_rowmajor)
    assert np.allclose(T[:3, :3], lm.rpy_to_matrix(0, 0, -math.pi / 2))
    assert np.allclose(T[:3, 3], [0.1, 0.2, 0.3])
    with pytest.raises(ValueError):
        lm.lidar_imu_extrinsic([0] * 12)
    with pytest.raises(ValueError):
        lm.lidar_imu_extrinsic([0] * 3)


def test_replay_superlio_extrinsic_is_rx_pi():
    yaml = pytest.importorskip("yaml")
    cfg = yaml.safe_load((REPO / "ros_pkgs/operator/localization_dashboard/replay/super_lio_mlx.yaml").read_text())
    vals = cfg["/**"]["ros__parameters"]["lio.extrinsic.lidar_imu"]
    T = lm.lidar_imu_extrinsic(vals)
    assert np.allclose(T, lm.make_T(lm.rpy_to_matrix(math.pi, 0, 0), [0, 0, 0]))


def test_trunk_from_body_closes_the_chain():
    T_trunk_lidar, T_imu_lidar = random_T(), random_T()
    T_trunk_imu = lm.trunk_from_body(T_trunk_lidar, T_imu_lidar)
    # trunk → imu → lidar 는 trunk → lidar 와 같아야 합니다.
    assert np.allclose(T_trunk_imu @ T_imu_lidar, T_trunk_lidar)


def test_odom_to_trunk_composition():
    T_world_imu, T_trunk_imu = random_T(), random_T()
    T_ot = lm.odom_to_trunk(T_world_imu, T_trunk_imu)
    # odom → trunk → imu 가 Super-LIO 의 world → imu 와 같아야 합니다(odom ≡ world).
    assert np.allclose(T_ot @ T_trunk_imu, T_world_imu)
    T_ow = random_T()
    assert np.allclose(lm.odom_to_trunk(T_world_imu, T_trunk_imu, T_ow), T_ow @ T_ot)


def test_identity_extrinsic_passes_pose_through():
    T = random_T()
    assert np.allclose(lm.odom_to_trunk(T, np.eye(4)), T)


def test_trunk_twist_rigid_body_against_finite_difference():
    """강체를 일정 속도로 움직여 두 시각의 trunk 위치 차분과 trunk_twist 결과를 비교합니다."""
    T_trunk_imu = lm.make_T(lm.rpy_to_matrix(math.pi, 0.1, -0.4), [0.12, -0.05, 0.2])
    T0 = random_T()
    v_w = np.array([0.4, -0.2, 0.05])  # IMU 원점 속도, world
    w_b = np.array([0.1, -0.3, 0.8])  # IMU frame 각속도
    dt = 1e-6

    def T_world_imu(t):
        # 몸체 frame 각속도 일정: R(t) = R0 Exp(w_b t)
        th = np.linalg.norm(w_b) * t
        k = w_b / np.linalg.norm(w_b)
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        R = T0[:3, :3] @ (np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K)
        return lm.make_T(R, T0[:3, 3] + v_w * t)

    Ta, Tb = lm.odom_to_trunk(T_world_imu(0), T_trunk_imu), lm.odom_to_trunk(T_world_imu(dt), T_trunk_imu)
    v_fd_world = (Tb[:3, 3] - Ta[:3, 3]) / dt
    w_fd_body = lm.so3_log(Ta[:3, :3].T @ Tb[:3, :3]) / dt
    v_t, w_t = lm.trunk_twist(T_world_imu(0), T_trunk_imu, v_w, w_b)
    assert np.allclose(v_t, Ta[:3, :3].T @ v_fd_world, atol=1e-5)
    assert np.allclose(w_t, w_fd_body, atol=1e-5)
    # 각속도는 trunk frame에서 장착 회전만큼 돌아갑니다.
    assert np.allclose(w_t, T_trunk_imu[:3, :3] @ w_b)


def test_trunk_twist_pure_translation_is_rotated_into_child_frame():
    T_world_imu = lm.make_T(lm.rpy_to_matrix(0, 0, math.pi / 2), [1, 2, 3])
    v_t, w_t = lm.trunk_twist(T_world_imu, np.eye(4), [0, 1, 0], [0, 0, 0])
    # world +y로 가는데 몸체가 +90° yaw 돌아 있으면 몸체 기준으로는 전진(+x)
    assert np.allclose(v_t, [1, 0, 0]) and np.allclose(w_t, 0)


def test_angular_from_poses():
    R0 = random_T()[:3, :3]
    w = np.array([0.2, -0.1, 0.5])
    assert np.allclose(lm.angular_from_poses(R0, R0, 0.05), 0)
    th = np.linalg.norm(w) * 0.05
    k = w / np.linalg.norm(w)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    R2 = R0 @ (np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K)
    assert np.allclose(lm.angular_from_poses(R0, R2, 0.05), w)
    assert lm.angular_from_poses(R0, R2, 0.0) is None
    assert lm.angular_from_poses(R0, R2, -0.1) is None


def test_so3_log_near_pi():
    R = lm.rpy_to_matrix(math.pi, 0, 0)
    v = lm.so3_log(R)
    assert np.isclose(np.linalg.norm(v), math.pi) and np.allclose(np.abs(v), [math.pi, 0, 0])


def test_empty_child_is_imu_body():
    assert lm.resolve_child("", ["imu"])
    assert lm.resolve_child("imu", ["imu"])
    assert not lm.resolve_child("mlx_lidar", ["imu"])
    assert not lm.resolve_child("base_link", [])


def test_parse_registration_env_from_repo():
    env = REPO / "ros_pkgs/operator/localization_dashboard/replay/registration/1115_superlio.env"
    reg = lm.parse_registration_env(env.read_text(encoding="utf-8"))
    assert reg == {"x": -48.4139, "y": 119.6130, "z": 1.4632, "roll": 0.022675, "pitch": -0.061329, "yaw": 1.776378}
    # 1115_superlio.json의 행렬(같은 정합)과 맞아야 합니다.
    import json
    M = np.array(json.loads(env.with_suffix(".json").read_text())["matrix"])
    assert np.allclose(lm.registration_T(reg), M, atol=1e-4)


def test_parse_registration_env_partial_and_comments():
    reg = lm.parse_registration_env("# c\nexport START_X=1.5  # m\nSTART_YAW=-2e-1\nOTHER=3\n")
    assert reg == {"x": 1.5, "y": 0.0, "z": 0.0, "roll": 0.0, "pitch": 0.0, "yaw": -0.2}


def test_voxel_map_dedup_and_cap():
    m = lm.VoxelMap(0.5, max_points=5)
    assert m.insert([[0.1, 0.1, 0.1], [0.2, 0.2, 0.2], [1.0, 0, 0], [np.nan, 0, 0]]) == 2
    assert m.insert([[0.3, 0.3, 0.3]]) == 0  # 같은 voxel
    assert m.insert([[-0.1, 0, 0]]) == 1  # 음수 쪽 voxel은 다름
    assert len(m) == 3 and m.points().shape == (3, 3)
    assert m.insert(np.arange(30, dtype=float).reshape(10, 3)) == 2 and m.full and len(m) == 5
    assert m.insert([[100.0, 0, 0]]) == 0
    m.clear()
    assert len(m) == 0 and not m.full and m.points().shape == (0, 3)


def test_transform_points():
    T = random_T()
    pts = RNG.normal(size=(10, 3))
    out = lm.transform_points(T, pts)
    assert out.dtype == np.float32
    assert np.allclose(out, (T @ np.c_[pts, np.ones(10)].T).T[:, :3], atol=1e-5)
