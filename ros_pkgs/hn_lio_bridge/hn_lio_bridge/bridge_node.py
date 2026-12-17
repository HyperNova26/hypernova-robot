# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""Super-LIO 출력을 Nav2 계약(pair360_map → odom → trunk, /odom)으로 바꾸는 노드.

입력(Super-LIO, TF는 launch에서 /lio/tf로 옮겨 이 나무에 섞이지 않게 함)
  /lio/odom        nav_msgs/Odometry  world → (빈 child = IMU 몸체), twist.linear는 world frame
  /lio/imu/odom    nav_msgs/Odometry  IMU 주기, twist.angular = 자이로(IMU frame). 각속도에만 씀
  /lio/cloud_world sensor_msgs/PointCloud2  world frame에 등록된 scan
출력
  /odom                  nav_msgs/Odometry odom → trunk, twist는 trunk frame
  /tf                    odom → trunk
  /tf_static             pair360_map → odom(초기 정합, 파라미터), odom → world(항등 별칭), trunk → <body_frame>
  /lio/cloud_registered  등록된 scan, frame odom, sensor-data QoS
  /lio/map               누적 voxel 지도, frame map_cloud_frame(기본 pair360_map), reliable + transient_local

odom ≡ Super-LIO world 입니다(world는 시작 자세에서 중력 정렬, 원점은 시작 IMU 위치). 그래서 기존 정합 파일
(replay/registration/1115_superlio.env, pair360_map ← world)을 pair360_map → odom에 그대로 씁니다.
TODO(S-005): 재위치추정(relocalization)이 없습니다. pair360_map → odom은 시작 때 한 번 정한 정적 변환이고
LIO drift를 고치지 않습니다. 재위치추정 노드가 생기면 publish_map_to_odom:=false로 끄고 그쪽이 냅니다.
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformException, TransformListener

from . import lio_math as lm

MAP_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
LIO_ODOM_QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=50, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.VOLATILE)


def _tf_msg(stamp, parent: str, child: str, T: np.ndarray) -> TransformStamped:
    m = TransformStamped()
    m.header.stamp = stamp
    m.header.frame_id, m.child_frame_id = parent, child
    m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = (float(v) for v in T[:3, 3])
    q = lm.matrix_to_quat(T[:3, :3])
    m.transform.rotation.x, m.transform.rotation.y, m.transform.rotation.z, m.transform.rotation.w = q
    return m


def _stamp_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class LioBridge(Node):
    def __init__(self, **kwargs):
        super().__init__("hn_lio_bridge", **kwargs)
        p = self.declare_parameter
        self.lio_odom_topic = p("lio_odom_topic", "/lio/odom").value
        self.lio_imu_odom_topic = p("lio_imu_odom_topic", "/lio/imu/odom").value
        self.lio_cloud_topic = p("lio_cloud_topic", "/lio/cloud_world").value
        self.lio_world_frame = p("lio_world_frame", "world").value
        self.lio_child_names = list(p("lio_child_names", ["imu"]).value)
        self.odom_frame = p("odom_frame", "odom").value
        self.base_frame = p("base_frame", "trunk").value
        self.map_frame = p("map_frame", "pair360_map").value
        self.lidar_frame = p("lidar_frame", "mlx_lidar").value
        self.body_frame = p("body_frame", "lio_imu").value
        self.extrinsic_source = p("extrinsic_source", "tf").value
        # Super-LIO 설정 파일을 그대로 이 노드에도 주면(/** 와일드카드) 같은 값을 읽습니다.
        self.lidar_imu = list(p("lio.extrinsic.lidar_imu", [0.0] * 3 + [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]).value)
        self.trunk_to_body_xyz = list(p("trunk_to_body_xyz", [0.0, 0.0, 0.0]).value)
        self.trunk_to_body_rpy = list(p("trunk_to_body_rpy", [0.0, 0.0, 0.0]).value)
        self.publish_map_to_odom = p("publish_map_to_odom", True).value
        reg = {k: float(p(f"map_to_odom.{k}", 0.0).value) for k in ("x", "y", "z", "roll", "pitch", "yaw")}
        reg_env = p("registration_env", "").value
        if reg_env:
            reg = lm.parse_registration_env(Path(reg_env).read_text(encoding="utf-8"))
            self.get_logger().info(f"pair360_map → odom을 {reg_env}에서 읽었습니다: {reg}")
        self.T_map_odom = lm.registration_T(reg)
        self.publish_world_alias = p("publish_world_alias", True).value
        self.publish_tf = p("publish_tf", True).value
        self.odom_topic = p("odom_topic", "/odom").value
        self.imu_odom_max_age = float(p("imu_odom_max_age", 0.1).value)
        self.cloud_out_topic = p("cloud_out_topic", "/lio/cloud_registered").value
        self.map_enable = p("map_enable", True).value
        self.map_topic = p("map_topic", "/lio/map").value
        self.map_cloud_frame = p("map_cloud_frame", self.map_frame).value
        self.map_voxel = float(p("map_voxel", 0.5).value)
        self.map_max_points = int(p("map_max_points", 1_000_000).value)
        self.map_insert_stride = max(1, int(p("map_insert_stride", 2).value))
        self.map_publish_period = float(p("map_publish_period", 2.0).value)
        if self.extrinsic_source not in ("tf", "param"):
            raise ValueError("extrinsic_source must be 'tf' or 'param'")
        if self.map_cloud_frame not in (self.map_frame, self.odom_frame):
            raise ValueError("map_cloud_frame must be map_frame or odom_frame")

        self.T_imu_lidar = lm.lidar_imu_extrinsic(self.lidar_imu)
        self.T_trunk_body: np.ndarray | None = None
        if self.extrinsic_source == "param":
            self.T_trunk_body = lm.make_T(lm.rpy_to_matrix(*self.trunk_to_body_rpy), self.trunk_to_body_xyz)

        self.tf_buffer = Buffer(cache_time=Duration(seconds=10))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_pub = TransformBroadcaster(self)
        self.static_pub = StaticTransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10)
        self.cloud_pub = self.create_publisher(PointCloud2, self.cloud_out_topic, qos_profile_sensor_data)
        self.map_pub = self.create_publisher(PointCloud2, self.map_topic, MAP_QOS) if self.map_enable else None
        self.create_subscription(Odometry, self.lio_odom_topic, self.on_lio_odom, LIO_ODOM_QOS)
        if self.lio_imu_odom_topic:
            self.create_subscription(Odometry, self.lio_imu_odom_topic, self.on_imu_odom, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, self.lio_cloud_topic, self.on_cloud, qos_profile_sensor_data)

        self.voxel_map = lm.VoxelMap(self.map_voxel, self.map_max_points) if self.map_enable else None
        self._map_dirty = False
        self._cloud_count = 0
        self._last_gyro: tuple[float, np.ndarray] | None = None  # (stamp s, ω IMU frame)
        self._prev: tuple[float, np.ndarray] | None = None  # (stamp s, R_world_imu)
        self._last_stamp = -math.inf
        self.dropped = 0
        self.published = 0
        self.angular_source = "none"

        self._send_static()
        if self.T_trunk_body is None:
            self.create_timer(0.5, self._try_extrinsic)
        if self.map_pub is not None:
            self.create_timer(self.map_publish_period, self._publish_map)

    # ------------------------------------------------------------ 정적 TF
    def _send_static(self) -> None:
        stamp = self.get_clock().now().to_msg()
        tfs = []
        if self.publish_map_to_odom:
            tfs.append(_tf_msg(stamp, self.map_frame, self.odom_frame, self.T_map_odom))
        if self.publish_world_alias and self.lio_world_frame != self.odom_frame:
            # odom ≡ world. /lio/path, /lio/cloud_world 같은 원래 토픽도 RViz에서 보이게 합니다.
            tfs.append(_tf_msg(stamp, self.odom_frame, self.lio_world_frame, np.eye(4)))
        if self.T_trunk_body is not None:
            # imu 몸체를 trunk 아래에 둡니다(lio_adapter.py --child-default <body_frame>가 이 TF로 mlx_lidar까지 갑니다).
            tfs.append(_tf_msg(stamp, self.base_frame, self.body_frame, self.T_trunk_body))
        if tfs:
            self.static_pub.sendTransform(tfs)

    def _try_extrinsic(self) -> None:
        if self.T_trunk_body is not None:
            return
        try:
            tf = self.tf_buffer.lookup_transform(self.base_frame, self.lidar_frame, Time())
        except TransformException as e:
            self.get_logger().warning(f"{self.base_frame} → {self.lidar_frame} TF를 기다립니다(LiDAR 장착, description/ URDF): {e}",
                                      throttle_duration_sec=5.0)
            return
        t, q = tf.transform.translation, tf.transform.rotation
        T_trunk_lidar = lm.pose_to_T((t.x, t.y, t.z), (q.x, q.y, q.z, q.w))
        self.T_trunk_body = lm.trunk_from_body(T_trunk_lidar, self.T_imu_lidar)
        self.get_logger().info(f"{self.base_frame} ← {self.body_frame}(Super-LIO IMU 몸체) = "
                               f"{np.round(self.T_trunk_body, 4).tolist()}")
        self._send_static()

    # ------------------------------------------------------------ 입력
    def on_imu_odom(self, msg: Odometry) -> None:
        a = msg.twist.twist.angular
        self._last_gyro = (_stamp_sec(msg.header.stamp), np.array([a.x, a.y, a.z]))

    def _angular(self, t: float, R: np.ndarray) -> np.ndarray:
        if self._last_gyro is not None and abs(self._last_gyro[0] - t) <= self.imu_odom_max_age:
            self.angular_source = "imu_odom"
            return self._last_gyro[1]
        if self._prev is not None:
            w = lm.angular_from_poses(self._prev[1], R, t - self._prev[0])
            if w is not None:
                self.angular_source = "pose_diff"
                return w
        self.angular_source = "none"
        return np.zeros(3)

    def _drop(self, why: str) -> None:
        self.dropped += 1
        if self.dropped == 1 or self.dropped % 100 == 0:
            self.get_logger().warning(f"/lio/odom {self.dropped}건 버림: {why}")

    def on_lio_odom(self, msg: Odometry) -> None:
        if msg.header.frame_id != self.lio_world_frame:
            return self._drop(f"frame_id '{msg.header.frame_id}' != '{self.lio_world_frame}'")
        if not lm.resolve_child(msg.child_frame_id, self.lio_child_names + [self.body_frame]):
            return self._drop(f"child_frame_id '{msg.child_frame_id}'는 Super-LIO IMU 몸체가 아닙니다")
        if self.T_trunk_body is None:
            return self._drop(f"{self.base_frame} ← IMU 외부 파라미터가 아직 없습니다")
        t = _stamp_sec(msg.header.stamp)
        if t < self._last_stamp:  # bag 재생을 처음부터 다시 함
            self.get_logger().warning("시간이 거꾸로 갔습니다. 각속도 차분과 누적 지도를 비웁니다")
            self._prev, self._last_gyro = None, None
            if self.voxel_map is not None:
                self.voxel_map.clear()
                self._map_dirty = True
        self._last_stamp = t
        pp, qq = msg.pose.pose.position, msg.pose.pose.orientation
        try:
            T_wi = lm.pose_to_T((pp.x, pp.y, pp.z), (qq.x, qq.y, qq.z, qq.w))
        except ValueError as e:
            return self._drop(str(e))
        w_body = self._angular(t, T_wi[:3, :3])
        self._prev = (t, T_wi[:3, :3])
        lv = msg.twist.twist.linear
        T_ot = lm.odom_to_trunk(T_wi, self.T_trunk_body)
        v_t, w_t = lm.trunk_twist(T_wi, self.T_trunk_body, (lv.x, lv.y, lv.z), w_body)

        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.odom_frame
        out.child_frame_id = self.base_frame
        p, q = out.pose.pose.position, out.pose.pose.orientation
        p.x, p.y, p.z = (float(v) for v in T_ot[:3, 3])
        q.x, q.y, q.z, q.w = lm.matrix_to_quat(T_ot[:3, :3])
        out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = (float(v) for v in v_t)
        out.twist.twist.angular.x, out.twist.twist.angular.y, out.twist.twist.angular.z = (float(v) for v in w_t)
        # Super-LIO는 공분산을 내지 않습니다. 0 그대로 둡니다(Nav2 controller·costmap은 쓰지 않음).
        self.odom_pub.publish(out)
        if self.publish_tf:
            self.tf_pub.sendTransform(_tf_msg(msg.header.stamp, self.odom_frame, self.base_frame, T_ot))
        self.published += 1

    def on_cloud(self, msg: PointCloud2) -> None:
        if msg.header.frame_id != self.lio_world_frame:
            self.get_logger().warning(f"점군 frame '{msg.header.frame_id}' != '{self.lio_world_frame}', 버립니다",
                                      throttle_duration_sec=5.0)
            return
        # odom ≡ world라 점은 그대로이고 frame 이름만 바꿉니다.
        msg.header.frame_id = self.odom_frame
        self.cloud_pub.publish(msg)
        if self.voxel_map is None or self.voxel_map.full:
            return
        self._cloud_count += 1
        if self._cloud_count % self.map_insert_stride:
            return
        pts = point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
        xyz = np.stack([pts["x"], pts["y"], pts["z"]], axis=1) if len(pts) else np.zeros((0, 3))
        if self.voxel_map.insert(xyz):
            self._map_dirty = True
        if self.voxel_map.full:
            self.get_logger().warning(f"누적 지도가 map_max_points={self.map_max_points}에 닿아 더 쌓지 않습니다")

    def _publish_map(self) -> None:
        if not self._map_dirty or self.voxel_map is None:
            return
        pts = self.voxel_map.points()
        if self.map_cloud_frame == self.map_frame:
            pts = lm.transform_points(self.T_map_odom, pts)
        header = Header(frame_id=self.map_cloud_frame, stamp=self.get_clock().now().to_msg())
        self.map_pub.publish(point_cloud2.create_cloud_xyz32(header, pts))
        self._map_dirty = False


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LioBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
