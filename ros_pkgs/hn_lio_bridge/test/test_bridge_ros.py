# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""실제 ROS 2(rclpy, DDS)로 브리지를 돌립니다. Super-LIO처럼 생긴 합성 발행자(/lio/odom: frame world, 빈 child,
world frame 속도, /lio/imu/odom 자이로, /lio/cloud_world)와 trunk → mlx_lidar 정적 TF를 주고 /odom, TF, 점군을 확인합니다.
rclpy가 없으면 건너뜁니다. 다른 시험과 섞이지 않게 별도 ROS_DOMAIN_ID와 localhost 탐색을 씁니다.
"""
import math
import os
import time
from pathlib import Path

import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")

from geometry_msgs.msg import TransformStamped  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data  # noqa: E402
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import PointCloud2  # noqa: E402
from sensor_msgs_py import point_cloud2  # noqa: E402
from std_msgs.msg import Header  # noqa: E402
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener  # noqa: E402

from hn_lio_bridge import lio_math as lm  # noqa: E402
from hn_lio_bridge.bridge_node import LioBridge  # noqa: E402

REPO = Path(__file__).resolve().parents[3]
ENV = REPO / "ros_pkgs/operator/localization_dashboard/replay/registration/1115_superlio.env"
RX_PI = [0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, -1.0]  # replay/super_lio_mlx.yaml과 같은 값
T_TRUNK_LIDAR = lm.make_T(lm.rpy_to_matrix(0.0, 0.2617994, 0.0), [0.16, 0.0, 0.10])  # 시험용(URDF front_lidar 가정값과 같은 크기)


def _T_from_tf(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    return lm.pose_to_T((t.x, t.y, t.z), (q.x, q.y, q.z, q.w))


def _T_from_pose(pose):
    p, q = pose.position, pose.orientation
    return lm.pose_to_T((p.x, p.y, p.z), (q.x, q.y, q.z, q.w))


@pytest.fixture()
def ros():
    os.environ["ROS_DOMAIN_ID"] = os.environ.get("HN_TEST_ROS_DOMAIN_ID", "87")
    os.environ.setdefault("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    yield ctx
    rclpy.shutdown(context=ctx)


def test_bridge_end_to_end(ros):
    bridge = LioBridge(context=ros, parameter_overrides=[
        Parameter("lio.extrinsic.lidar_imu", value=RX_PI),
        Parameter("registration_env", value=str(ENV)),
        Parameter("map_insert_stride", value=1),
        Parameter("map_publish_period", value=0.2),
    ])
    fake = Node("fake_super_lio", context=ros)
    ex = SingleThreadedExecutor(context=ros)
    ex.add_node(bridge)
    ex.add_node(fake)

    got = {"odom": [], "cloud": [], "map": []}
    fake.create_subscription(Odometry, "/odom", got["odom"].append, 10)
    fake.create_subscription(PointCloud2, "/lio/cloud_registered", got["cloud"].append, qos_profile_sensor_data)
    map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    fake.create_subscription(PointCloud2, "/lio/map", got["map"].append, map_qos)
    buf = Buffer()
    TransformListener(buf, fake)
    lio_odom = fake.create_publisher(Odometry, "/lio/odom", 100)  # Super-LIO: reliable depth 100
    imu_odom = fake.create_publisher(Odometry, "/lio/imu/odom", 10)
    lio_cloud = fake.create_publisher(PointCloud2, "/lio/cloud_world", 10)
    static = StaticTransformBroadcaster(fake)
    m = TransformStamped()
    m.header.frame_id, m.child_frame_id = "trunk", "mlx_lidar"
    m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = T_TRUNK_LIDAR[:3, 3]
    (m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z,
     m.transform.rotation.w) = lm.matrix_to_quat(T_TRUNK_LIDAR[:3, :3])
    static.sendTransform(m)

    def spin_until(cond, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not cond():
            ex.spin_once(timeout_sec=0.05)
        return cond()

    assert spin_until(lambda: bridge.T_trunk_body is not None), "브리지가 trunk → mlx_lidar TF를 받지 못함"

    # IMU 몸체 자세(Super-LIO world → imu). 손 리그처럼 IMU z가 아래(Rx(pi))이고 yaw 0.7 rad.
    R_wi = lm.rpy_to_matrix(0.0, 0.0, 0.7) @ lm.rpy_to_matrix(math.pi, 0.0, 0.0)
    T_wi = lm.make_T(R_wi, [1.0, -2.0, 0.3])
    v_w = np.array([0.5, 0.1, 0.0])  # world frame
    w_imu = np.array([0.0, 0.0, -0.4])  # IMU frame(z 아래) → 위에서 보면 +0.4 rad/s yaw
    stamp = rclpy.time.Time(seconds=100, nanoseconds=0).to_msg()

    g = Odometry()
    g.header.stamp, g.header.frame_id = stamp, "world"
    g.twist.twist.angular.x, g.twist.twist.angular.y, g.twist.twist.angular.z = w_imu
    o = Odometry()
    o.header.stamp, o.header.frame_id = stamp, "world"  # child_frame_id 빈 값(Super-LIO 그대로)
    o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = T_wi[:3, 3]
    q = lm.matrix_to_quat(R_wi)
    o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = q
    o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = v_w  # angular은 Super-LIO처럼 0
    pts = np.array([[5.0, 0.0, 0.0], [5.1, 0.1, 0.0], [0.0, 3.0, 1.0]], np.float32)
    cloud = point_cloud2.create_cloud_xyz32(Header(frame_id="world", stamp=stamp), pts)

    def publish_all():
        imu_odom.publish(g)
        lio_odom.publish(o)
        lio_cloud.publish(cloud)

    assert spin_until(lambda: (publish_all() or True) and got["odom"] and got["cloud"] and got["map"], 15.0), \
        {k: len(v) for k, v in got.items()}

    # /odom: odom → trunk, pose = T_wi · (T_trunk_imu)⁻¹
    T_trunk_imu = T_TRUNK_LIDAR @ lm.invert(lm.lidar_imu_extrinsic(RX_PI))
    expect = T_wi @ lm.invert(T_trunk_imu)
    od = got["odom"][-1]
    assert (od.header.frame_id, od.child_frame_id) == ("odom", "trunk")
    assert (od.header.stamp.sec, od.header.stamp.nanosec) == (100, 0)
    assert np.allclose(_T_from_pose(od.pose.pose), expect, atol=1e-6)
    v_t, w_t = lm.trunk_twist(T_wi, T_trunk_imu, v_w, w_imu)
    tw = od.twist.twist
    assert np.allclose([tw.linear.x, tw.linear.y, tw.linear.z], v_t, atol=1e-6)
    assert np.allclose([tw.angular.x, tw.angular.y, tw.angular.z], w_t, atol=1e-6)
    assert bridge.angular_source == "imu_odom"
    # 같은 각속도를 world로 돌리면 위에서 본 yaw +0.4 rad/s여야 합니다(trunk는 LiDAR 15° 숙임만큼 기울어 있음).
    w_world = expect[:3, :3] @ [tw.angular.x, tw.angular.y, tw.angular.z]
    assert np.allclose(w_world, [0.0, 0.0, 0.4], atol=1e-6)

    # TF: pair360_map → odom(정합) → trunk, 그리고 대시보드 사슬 pair360_map → world … lio_imu → mlx_lidar
    reg = lm.registration_T(lm.parse_registration_env(ENV.read_text()))
    t100 = Time(seconds=100)
    assert spin_until(lambda: buf.can_transform("pair360_map", "trunk", t100), 5.0)
    assert np.allclose(_T_from_tf(buf.lookup_transform("pair360_map", "trunk", t100)), reg @ expect, atol=1e-5)
    assert np.allclose(_T_from_tf(buf.lookup_transform("pair360_map", "mlx_lidar", t100)),
                       reg @ T_wi @ lm.lidar_imu_extrinsic(RX_PI), atol=1e-5)
    assert np.allclose(_T_from_tf(buf.lookup_transform("odom", "world", Time())), np.eye(4))
    assert np.allclose(_T_from_tf(buf.lookup_transform("trunk", "lio_imu", Time())), T_trunk_imu, atol=1e-6)

    # 점군: frame만 odom으로(점 그대로), 지도는 pair360_map으로 옮긴 voxel 점
    c = got["cloud"][-1]
    assert c.header.frame_id == "odom"
    mp = got["map"][-1]
    assert mp.header.frame_id == "pair360_map"
    xyz = point_cloud2.read_points_numpy(mp, field_names=("x", "y", "z"))
    assert len(xyz) == 2  # 0.5 m voxel: (5.0,0,0)과 (5.1,0.1,0)은 같은 칸
    want = lm.transform_points(reg, pts[[0, 2]])
    assert all(np.min(np.linalg.norm(xyz - w, axis=1)) < 1e-3 for w in want)

    # 다른 frame·child는 버립니다.
    dropped = bridge.dropped
    bad = Odometry()
    bad.header.stamp, bad.header.frame_id, bad.child_frame_id = stamp, "world", "mlx_lidar"
    bad.pose.pose.orientation.w = 1.0
    lio_odom.publish(bad)
    assert spin_until(lambda: bridge.dropped > dropped, 3.0)

    ex.shutdown()
    fake.destroy_node()
    bridge.destroy_node()
