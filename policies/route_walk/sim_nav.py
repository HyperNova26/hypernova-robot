# SPDX-License-Identifier: Apache-2.0
"""시뮬레이터와 Nav2를 잇는 ROS 2 연결(G-009). 시험 하네스(state_scenarios.py --nav)가 만들어 씁니다. 실기에는 없습니다.

구독
  /cmd_vel  geometry_msgs/Twist(Nav2 Jazzy 기본). 정책 속도 명령 [vx m/s, vy m/s, wz rad/s]으로 씁니다.
            정책이 학습한 범위로 자르고, wall 시간으로 cmd_timeout_s 넘게 안 오면 0(정지)입니다.
발행(stamp는 모두 시뮬레이션 시간, 하네스가 내는 /clock과 같음)
  /tf_static  pair360_map → odom(항등. 시뮬레이터는 위치를 정확히 알므로 drift가 없음), trunk → mlx_lidar(URDF 장착 위치)
  /tf         odom → trunk(정책 스텝마다)
  /odom       nav_msgs/Odometry, odom → trunk. twist는 trunk frame
  /localization/odometry  nav_msgs/Odometry, pair360_map → mlx_lidar(S-005 대시보드 인터페이스와 같은 토픽·frame)
  /localization/status    hn_interfaces/LocalizationStatus, scan마다 TRACKING(시뮬레이터 정답 위치)
  /lidar/points           sensor_msgs/PointCloud2(x, y, z float32), frame mlx_lidar. 지면과 장애물 모두
  /lidar/obstacle_points  같은 scan에서 지면이 아닌 점만(Nav2 obstacle layer 입력. 지면 분리는 시뮬레이터 정답)
TF 나무: pair360_map → odom → trunk → mlx_lidar. 대시보드가 보는 pair360_map → mlx_lidar는 이 사슬로 이어집니다.
전용 rclpy Context와 스레드를 씁니다(sim_ros.SimRos와 같은 방식).
"""
from __future__ import annotations

import math
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from tf2_msgs.msg import TFMessage

from hn_interfaces.msg import LocalizationStatus

MAP_FRAME, ODOM_FRAME, BASE_FRAME, LIDAR_FRAME = "pair360_map", "odom", "trunk", "mlx_lidar"


def quat_from_rot(R) -> tuple[float, float, float, float]:
    """회전 행렬 → 쿼터니언 (x, y, z, w)."""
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
    return x / n, y / n, z / n, w / n


def _stamp(msg_header, t: float) -> None:
    ns = int(round(max(t, 0.0) * 1e9))
    msg_header.stamp.sec, msg_header.stamp.nanosec = ns // 1_000_000_000, ns % 1_000_000_000


def _tf(t: float, parent: str, child: str, pos, quat_xyzw) -> TransformStamped:
    m = TransformStamped()
    _stamp(m.header, t)
    m.header.frame_id, m.child_frame_id = parent, child
    m.transform.translation.x, m.transform.translation.y, m.transform.translation.z = (float(v) for v in pos)
    q = m.transform.rotation
    q.x, q.y, q.z, q.w = (float(v) for v in quat_xyzw)
    return m


def _cloud(t: float, frame: str, pts: np.ndarray) -> PointCloud2:
    pts = np.ascontiguousarray(pts, np.float32).reshape(-1, 3)
    m = PointCloud2()
    _stamp(m.header, t)
    m.header.frame_id = frame
    m.height, m.width = 1, len(pts)
    m.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, n in enumerate("xyz")]
    m.is_bigendian, m.point_step, m.row_step, m.is_dense = False, 12, 12 * len(pts), True
    m.data = pts.tobytes()
    return m


class SimNav:
    """mount_pos, mount_rot: trunk 기준 LiDAR 장착 위치 [m]와 회전(센서 → trunk). cmd_limits: 정책 명령 범위 (vx, vy, wz) 절댓값."""

    def __init__(self, *, mount_pos, mount_rot, cmd_limits=(1.0, 1.0, 1.0), cmd_timeout_s: float = 0.5,
                 node_name: str = "hn_sim_nav"):
        self.mount_pos = np.asarray(mount_pos, np.float64)
        self.mount_rot = np.asarray(mount_rot, np.float64)
        self.cmd_limits = np.asarray(cmd_limits, np.float64)
        self.cmd_timeout_s = cmd_timeout_s
        self._lock = threading.Lock()
        self._cmd = np.zeros(3)
        self._cmd_wall = -math.inf
        self.n_cmd = self.n_scan = self.n_state = 0
        self._closed = False
        self._ctx = Context()
        rclpy.init(args=[], context=self._ctx)
        self._node = Node(node_name, context=self._ctx, enable_rosout=False, start_parameter_services=False,
                          parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, False)])
        n = self._node
        self._sub = n.create_subscription(Twist, "/cmd_vel", self._on_cmd, 10)
        static_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self._tf_static = n.create_publisher(TFMessage, "/tf_static", static_qos)
        self._tf = n.create_publisher(TFMessage, "/tf", 10)
        self._odom = n.create_publisher(Odometry, "/odom", 10)
        self._loc_odom = n.create_publisher(Odometry, "/localization/odometry", 10)
        self._loc_status = n.create_publisher(LocalizationStatus, "/localization/status", 10)
        self._points = n.create_publisher(PointCloud2, "/lidar/points", 5)
        self._obstacles = n.create_publisher(PointCloud2, "/lidar/obstacle_points", 5)
        self._static_sent = False
        self._executor = SingleThreadedExecutor(context=self._ctx)
        self._executor.add_node(n)
        self._thread = threading.Thread(target=self._executor.spin, name="hn_sim_nav", daemon=True)
        self._thread.start()

    # ------------------------------------------------------------------ 명령
    def _on_cmd(self, msg: Twist) -> None:
        c = np.clip([msg.linear.x, msg.linear.y, msg.angular.z], -self.cmd_limits, self.cmd_limits)
        with self._lock:
            self._cmd, self._cmd_wall = np.asarray(c, np.float64), time.monotonic()
            self.n_cmd += 1

    def command(self) -> np.ndarray:
        """지금 쓸 정책 속도 명령. 마지막 /cmd_vel이 오래됐으면 0."""
        with self._lock:
            fresh = time.monotonic() - self._cmd_wall <= self.cmd_timeout_s
            return (self._cmd if fresh else np.zeros(3)).astype(np.float32)

    # ------------------------------------------------------------------ 발행
    def _send_static(self, t: float) -> None:
        msg = TFMessage(transforms=[_tf(t, MAP_FRAME, ODOM_FRAME, (0, 0, 0), (0, 0, 0, 1)),
                                    _tf(t, BASE_FRAME, LIDAR_FRAME, self.mount_pos, quat_from_rot(self.mount_rot))])
        self._tf_static.publish(msg)
        self._static_sent = True

    def publish_state(self, t: float, pos, rot, lin_vel_b, ang_vel_b) -> None:
        """정책 스텝마다: odom → trunk TF와 /odom, /localization/odometry. pos·rot은 trunk의 world 위치와 회전 행렬(몸체 → world)."""
        with self._lock:
            if self._closed:
                return
        if not self._static_sent:
            self._send_static(t)
        pos = np.asarray(pos, np.float64)
        R = np.asarray(rot, np.float64).reshape(3, 3)
        q = quat_from_rot(R)
        self._tf.publish(TFMessage(transforms=[_tf(t, ODOM_FRAME, BASE_FRAME, pos, q)]))
        v_b, w_b = np.asarray(lin_vel_b, np.float64), np.asarray(ang_vel_b, np.float64)
        self._odom.publish(self._odometry(t, ODOM_FRAME, BASE_FRAME, pos, q, v_b, w_b))
        # LiDAR frame의 위치·속도(S-005의 /localization/odometry는 pair360_map → mlx_lidar)
        lp, lR = pos + R @ self.mount_pos, R @ self.mount_rot
        lv = self.mount_rot.T @ (v_b + np.cross(w_b, self.mount_pos))
        lw = self.mount_rot.T @ w_b
        self._loc_odom.publish(self._odometry(t, MAP_FRAME, LIDAR_FRAME, lp, quat_from_rot(lR), lv, lw))
        self.n_state += 1

    @staticmethod
    def _odometry(t, parent, child, pos, q, v, w) -> Odometry:
        m = Odometry()
        _stamp(m.header, t)
        m.header.frame_id, m.child_frame_id = parent, child
        p = m.pose.pose
        p.position.x, p.position.y, p.position.z = (float(x) for x in pos)
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = (float(x) for x in q)
        m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.linear.z = (float(x) for x in v)
        m.twist.twist.angular.x, m.twist.twist.angular.y, m.twist.twist.angular.z = (float(x) for x in w)
        return m

    def publish_scan(self, t: float, pts_sensor, obstacle) -> None:
        """scan마다: 센서 frame 점 전체와 장애물 점, 위치추정 상태(TRACKING)."""
        with self._lock:
            if self._closed:
                return
        pts = np.asarray(pts_sensor, np.float32).reshape(-1, 3)
        self._points.publish(_cloud(t, LIDAR_FRAME, pts))
        self._obstacles.publish(_cloud(t, LIDAR_FRAME, pts[np.asarray(obstacle, bool)]))
        st = LocalizationStatus()
        _stamp(st.header, t)
        st.header.frame_id = MAP_FRAME
        st.status = LocalizationStatus.STATUS_TRACKING
        self._loc_status.publish(st)
        self.n_scan += 1

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
        self._executor.shutdown()
        self._thread.join(timeout=2.0)
        self._node.destroy_node()
        self._ctx.try_shutdown()
