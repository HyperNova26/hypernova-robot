# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""실기 LiDAR 점군에서 지면을 빼고 장애물 점만 Nav2에 내는 ROS 2 노드. 분류는 core.GroundSegmenter가 하고 여기서는 메시지와 TF만 다룹니다.

구독  /lidar/points            sensor_msgs/PointCloud2(x, y, z FLOAT32 필수, 다른 필드는 무시), frame은 메시지 header(기본 mlx_lidar)
발행  /lidar/obstacle_points   같은 stamp·frame, 장애물 점만(x, y, z FLOAT32, point_step 12. 시뮬레이터 sim_nav.py와 같은 꼴)
      /lidar/ground_points     publish_ground_points가 true일 때만, 같은 꼴의 지면 점(디버그용)
TF    gravity_frame(기본 odom, z가 연직 위) ← 센서 frame, gravity_frame ← base_frame(기본 trunk)을 scan stamp에서 찾습니다.
      변환이 없으면 그 scan은 건너뜁니다(빈 점군을 내지 않음: 내면 costmap이 장애물을 지움).
      LIO는 scan을 처리한 뒤에 그 시각의 TF를 내므로 tf_timeout_s만큼 기다립니다. 그동안 TF를 받도록 점군 콜백은 따로의
      callback group이고, 노드는 MultiThreadedExecutor(스레드 2개)로 돕니다(같은 프로세스에 넣을 때도 그렇게 돌려야 함).
"""
from __future__ import annotations

import time

import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformException, TransformListener

from .cloud import xyz_bytes, xyz_from_fields
from .core import GROUND, OBSTACLE, GroundSegmenter, Params, make_transform, quat_matrix

CORE_PARAMS = Params()


def transform_matrix(ts) -> np.ndarray:
    """geometry_msgs/TransformStamped → 4x4(자식 → 부모)."""
    q, t = ts.transform.rotation, ts.transform.translation
    return make_transform(quat_matrix(q.x, q.y, q.z, q.w), (t.x, t.y, t.z))


def make_cloud(header, pts: np.ndarray) -> PointCloud2:
    m = PointCloud2()
    m.header = header
    m.height, m.width = 1, len(pts)
    m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]
    m.is_bigendian, m.point_step, m.row_step, m.is_dense = False, 12, 12 * len(pts), True
    m.data = xyz_bytes(pts)
    return m


class GroundSegNode(Node):
    def __init__(self, **kwargs):
        super().__init__("hn_ground_seg", **kwargs)
        g = self.declare_parameter
        self.input_topic = g("input_topic", "/lidar/points").value
        self.obstacle_topic = g("obstacle_topic", "/lidar/obstacle_points").value
        self.ground_topic = g("ground_topic", "/lidar/ground_points").value
        self.publish_ground = bool(g("publish_ground_points", False).value)
        self.gravity_frame = g("gravity_frame", "odom").value
        self.base_frame = g("base_frame", "trunk").value
        self.tf_timeout = Duration(seconds=float(g("tf_timeout_s", 0.05).value))
        self.stats_period = float(g("stats_period_s", 10.0).value)
        core = {}
        for name, default in vars(CORE_PARAMS).items():
            v = g(name, list(default) if isinstance(default, tuple) else default,
                  ParameterDescriptor(dynamic_typing=True)).value   # yaml의 1과 1.0을 모두 받음
            core[name] = tuple(float(x) for x in v) if isinstance(default, tuple) else type(default)(v)
        self.seg = GroundSegmenter(Params.from_dict(core))

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)       # TF 구독은 기본 callback group
        out_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_obs = self.create_publisher(PointCloud2, self.obstacle_topic, out_qos)
        self.pub_ground = self.create_publisher(PointCloud2, self.ground_topic, out_qos) if self.publish_ground else None
        self.sub = self.create_subscription(PointCloud2, self.input_topic, self.on_cloud, qos_profile_sensor_data,
                                            callback_group=MutuallyExclusiveCallbackGroup())
        self._stats = {"scans": 0, "skipped": 0, "ms": [], "points": 0, "obstacles": 0}
        self._last_stats = time.monotonic()
        self.get_logger().info(
            f"{self.input_topic} → {self.obstacle_topic}, 중력 frame {self.gravity_frame}, 몸통 frame {self.base_frame}, "
            f"장애물 높이대 {self.seg.p.obstacle_min_height_m}..{self.seg.p.obstacle_max_height_m} m")

    def on_cloud(self, msg: PointCloud2) -> None:
        stamp = Time.from_msg(msg.header.stamp)
        try:
            T_gs = transform_matrix(self.tf_buffer.lookup_transform(self.gravity_frame, msg.header.frame_id, stamp, self.tf_timeout))
            T_gb = transform_matrix(self.tf_buffer.lookup_transform(self.gravity_frame, self.base_frame, stamp, self.tf_timeout))
        except TransformException as e:
            self._stats["skipped"] += 1
            self.get_logger().warn(f"TF 없음, scan 건너뜀: {e}", throttle_duration_sec=5.0)
            return
        t0 = time.perf_counter()
        try:
            pts = xyz_from_fields(msg.fields, msg.data, msg.point_step, msg.width * msg.height, msg.is_bigendian)
        except ValueError as e:
            self._stats["skipped"] += 1
            self.get_logger().error(f"점군 형식 오류, scan 건너뜀: {e}", throttle_duration_sec=5.0)
            return
        res = self.seg.segment(pts, T_gs, T_gb)
        obs = pts[res.labels == OBSTACLE]
        self.pub_obs.publish(make_cloud(msg.header, obs))
        if self.pub_ground is not None:
            self.pub_ground.publish(make_cloud(msg.header, pts[res.labels == GROUND]))
        s = self._stats
        s["scans"] += 1
        s["ms"].append((time.perf_counter() - t0) * 1e3)
        s["points"] += len(pts)
        s["obstacles"] += len(obs)
        self._report()

    def _report(self) -> None:
        now = time.monotonic()
        if self.stats_period <= 0 or now - self._last_stats < self.stats_period:
            return
        s = self._stats
        if s["scans"]:
            ms = np.asarray(s["ms"])
            self.get_logger().info(
                f"scan {s['scans']}개(건너뜀 {s['skipped']}), 처리 평균 {ms.mean():.1f} ms · 최대 {ms.max():.1f} ms, "
                f"점 평균 {s['points'] / s['scans']:.0f} · 장애물 평균 {s['obstacles'] / s['scans']:.0f}")
        self._stats = {"scans": 0, "skipped": 0, "ms": [], "points": 0, "obstacles": 0}
        self._last_stats = now


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GroundSegNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
