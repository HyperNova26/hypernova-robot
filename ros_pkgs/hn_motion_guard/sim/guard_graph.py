# SPDX-License-Identifier: Apache-2.0
"""Publish deterministic guard inputs on a local ROS graph and wait for fresh decisions."""
import math
import struct
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TransformStamped
from hn_interfaces.msg import DeviceFault, LocalizationStatus, LocomotionStatus, RobotState
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import BatteryState, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage

from sim_support import SIM_AXES


def transform(header, child, x):
    tf = TransformStamped(header=header, child_frame_id=child)
    tf.transform.translation.x = x
    tf.transform.rotation.w = 1.0
    return TFMessage(transforms=[tf])


def odometry(header, child, x, vx):
    odom = Odometry(header=header, child_frame_id=child)
    odom.pose.pose.position.x = x
    odom.pose.pose.orientation.w = 1.0
    odom.twist.twist.linear.x = vx
    return odom


class Sim:
    def __init__(self, node, process, *, external_device=False):
        self.node, self.process = node, process
        self.ns = 1_000_000_000
        self.yaw = 0.
        self.diag, self.state = {}, RobotState()
        self.reasons = []
        sticky = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publish = {}
        for topic, msg, qos in [
            ('/clock', Clock, 1), ('/tf_static', TFMessage, sticky), ('/tf', TFMessage, 10),
            ('/odom', Odometry, 10), ('/localization/odometry', Odometry, 10),
            ('/localization/status', LocalizationStatus, 10),
            ('/locomotion/status', LocomotionStatus, sticky),
            ('/sw/device/fault', DeviceFault, sticky), ('/sw/device/battery', BatteryState, sticky),
            ('/lidar/obstacle_points', PointCloud2, 5), ('/lidar/points', PointCloud2, 5),
        ]:
            if external_device and topic.startswith('/sw/device/'):
                continue
            self.publish[topic] = node.create_publisher(msg, topic, qos).publish
        node.create_subscription(DiagnosticArray, '/sim/guard/diagnostics', self.report, 1)
        node.create_subscription(RobotState, '/sim/guard/robot_state', self.on_state, 1)
        initial = Header(frame_id='pair360_map', stamp=Time(nanoseconds=self.ns).to_msg())
        static = transform(initial, 'odom', 10.0)
        mount = Header(frame_id='trunk', stamp=initial.stamp)
        static.transforms.extend(transform(mount, 'mlx_lidar', 0.3).transforms)
        self.publish['/tf_static'](static)

    def report(self, msg):
        self.diag = {item.key: item.value for item in msg.status[0].values}
        self.reasons.append(self.diag['reason'])

    def on_state(self, msg):
        self.state = msg

    def tick(self, vx=0.0, localization=True, estop=False, paused=False, raw=True,
             axes=SIM_AXES, locomotion=True, lidar_offset=0., lidar_yaw=0., lidar_delay_ns=0, wz=0.):
        if paused:
            return
        self.ns += 20_000_000
        stamp = Time(nanoseconds=self.ns).to_msg()
        body = Header(stamp=stamp, frame_id='trunk')
        odom = Header(stamp=stamp, frame_id='odom')
        world = Header(stamp=stamp, frame_id='pair360_map')
        self.publish['/clock'](Clock(clock=stamp))
        self.yaw += wz * .02
        trunk = odometry(odom, 'trunk', 2.0, vx)
        trunk.pose.pose.orientation.z = math.sin(self.yaw / 2)
        trunk.pose.pose.orientation.w = math.cos(self.yaw / 2)
        trunk.twist.twist.angular.z = wz
        tf = transform(odom, 'trunk', 2.0)
        tf.transforms[0].transform.rotation = trunk.pose.pose.orientation
        self.publish['/tf'](tf)
        self.publish['/odom'](trunk)
        lidar_header = Header(frame_id='pair360_map', stamp=Time(
            nanoseconds=self.ns - lidar_delay_ns).to_msg())
        # Position in map, twist in the sensor frame. The mount is 0.3 m ahead.
        lidar = odometry(lidar_header, 'mlx_lidar', 12. + .3 * math.cos(self.yaw) + lidar_offset, vx)
        lidar.pose.pose.position.y = .3 * math.sin(self.yaw)
        lidar.pose.pose.orientation.z = math.sin((self.yaw + lidar_yaw) / 2)
        lidar.pose.pose.orientation.w = math.cos((self.yaw + lidar_yaw) / 2)
        lidar.twist.twist.linear.y = .3 * wz
        lidar.twist.twist.angular.z = wz
        self.publish['/localization/odometry'](lidar)
        if localization:
            self.publish['/localization/status'](LocalizationStatus(
                header=world, status=LocalizationStatus.STATUS_TRACKING))
        if locomotion:
            self.publish['/locomotion/status'](LocomotionStatus(
                header=Header(stamp=Time(nanoseconds=time.time_ns()).to_msg()),
                sim_time_s=self.ns / 1e9, code=LocomotionStatus.CODE_STANDING,
                state='STANDING', severity=LocomotionStatus.SEVERITY_OK))
        if estop is not None and '/sw/device/fault' in self.publish:
            self.publish['/sw/device/fault'](DeviceFault(
                header=body, mcu_link=DeviceFault.LINK_CONNECTED, estop_pressed=estop,
                joint_names=axes, motor_fault_codes=[0] * len(axes)))
        if '/sw/device/battery' in self.publish:
            self.publish['/sw/device/battery'](BatteryState(header=body, present=True, percentage=0.8))
        fields = [PointField(name=n, offset=4*i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate('xyz')]
        self.publish['/lidar/obstacle_points'](PointCloud2(
            header=Header(stamp=stamp, frame_id='mlx_lidar'), height=1, width=0, fields=fields,
            point_step=12, row_step=0, is_dense=True))
        if raw:
            self.publish['/lidar/points'](PointCloud2(
                header=Header(stamp=stamp, frame_id='mlx_lidar'), height=1, width=1, fields=fields,
                point_step=12, row_step=12, is_dense=True, data=struct.pack('<fff', 2.0, 0.0, 0.2)))

    def wait(self, condition, timeout=3.0, **inputs):
        """매 시험 구간에 새로 받은 판정만 사용합니다. /clock이 멈춰도 계속 확인합니다."""
        start = time.monotonic()
        previous = self.diag
        while time.monotonic() - start < timeout:
            if self.process.poll() is not None:
                raise RuntimeError(f'guard exited: {self.process.returncode}')
            deadline = time.monotonic() + 0.02
            self.tick(**inputs)
            while (remaining := deadline - time.monotonic()) > 0:
                rclpy.spin_once(self.node, timeout_sec=remaining)
            elapsed = time.monotonic() - start
            if self.diag is not previous and condition(self.diag, elapsed):
                return elapsed
            previous = self.diag
        raise TimeoutError(f'guard timeout: {self.diag}, state={self.state}')
