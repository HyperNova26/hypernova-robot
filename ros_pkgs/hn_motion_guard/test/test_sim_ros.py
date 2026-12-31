# SPDX-License-Identifier: Apache-2.0
"""격리된 ROS 2 그래프에서 M1 감시 노드의 판정과 읽기 전용 경계를 시험합니다."""

import math
import os
from pathlib import Path
import struct
import subprocess
import time

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TransformStamped
from hn_interfaces.msg import (
    DeviceFault, LocalizationStatus, LocomotionStatus, RobotState, RunTarget, Validity,
)
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import BatteryState, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage
from sim_support import SIM_AXES, terminate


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
            assert self.process.poll() is None, f'guard exited: {self.process.returncode}'
            deadline = time.monotonic() + 0.02
            self.tick(**inputs)
            while (remaining := deadline - time.monotonic()) > 0:
                rclpy.spin_once(self.node, timeout_sec=remaining)
            elapsed = time.monotonic() - start
            if self.diag is not previous and condition(self.diag, elapsed):
                return elapsed
            previous = self.diag
        pytest.fail(f'guard timeout: {self.diag}, state={self.state}')


@pytest.fixture
def sim(monkeypatch, tmp_path):
    domain = os.getenv('HN_M27_GUARD_DOMAIN', str(30 + os.getpid() % 70))
    if not (domain.isascii() and domain.isdecimal() and len(domain) <= 2 and 1 <= int(domain) <= 99):
        pytest.fail('HN_M27_GUARD_DOMAIN must be a dedicated local domain in 1..99')
    monkeypatch.setenv('ROS_DOMAIN_ID', str(int(domain)))
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    monkeypatch.delenv('ROS_STATIC_PEERS', raising=False)
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    prefix = Path(get_package_prefix('hn_motion_guard'))
    executable = prefix / 'lib' / 'hn_motion_guard' / 'guard_monitor'
    rclpy.init(args=[])
    node = rclpy.create_node('sim_guard_probe')
    probe = Sim(node, subprocess.Popen([str(executable)]))
    try:
        yield probe
    finally:
        terminate(probe.process)
        node.destroy_node()
        rclpy.shutdown()


def test_read_only_sim_guard(sim):
    def ready(d, _):
        return d['reason'] == 'READY' and d['stop_confirmed'] == 'true'

    def blocked(reason):
        def check(d, _):
            return d['reason'] == reason and all(d[k] == 'false' for k in (
                'auto_eligible', 'teleop_eligible', 'resume_eligible'))
        return check

    sim.wait(lambda d, t: ready(d, t) and sim.state.pose_validity.value == Validity.VALID,
             timeout=8.0)
    assert sim.diag['auto_eligible'] == sim.diag['teleop_eligible'] == 'true'
    assert sim.state.run_target.value == RunTarget.SIM
    assert sim.state.header.frame_id == 'pair360_map'
    assert sim.state.pose.position.x == pytest.approx(12.0)
    assert sim.state.battery_ratio == pytest.approx(0.8)
    outputs = dict(sim.node.get_publisher_names_and_types_by_node('hn_motion_guard', '/'))
    assert {'/sim/guard/diagnostics', '/sim/guard/robot_state'} <= outputs.keys()
    assert not any(name.endswith(('/cmd_vel', '/joint_cmd')) for name in outputs)

    sim.wait(lambda d, _: sim.state.twist.linear.x > 0.05 and d['stop_confirmed'] == 'false',
             vx=0.06)
    assert sim.wait(ready) >= 0.48  # 0.5초 연속 정지, 한 주기의 관측 오차

    def held(d, _):
        return (d['reason'] == 'HELD' and d['resume_eligible'] == 'true'
                and d['auto_eligible'] == d['teleop_eligible'] == 'false')

    sim.wait(blocked('LOCALIZATION_STALE'), localization=False)
    sim.wait(held)
    assert sim.wait(blocked('CLOCK_STALE'), paused=True) >= 0.26
    sim.wait(held)
    sim.wait(blocked('SCAN_STALE'), raw=False)
    sim.wait(held)
    sim.wait(blocked('DEVICE_INVALID'), axes=SIM_AXES[:-1])
    sim.wait(held)
    sim.wait(blocked('ESTOP'), estop=True)
    sim.wait(lambda d, t: t >= 0.8 and blocked('ESTOP')(d, t), estop=None)
    assert sim.diag['estop_input'] == 'unknown'
    sim.wait(lambda d, t: d['estop_input'] == 'false' and blocked('ESTOP')(d, t))
    assert sim.diag['estop_latched'] == 'true'


def test_f02_sim_body_twist_during_rotation(sim):
    readings = []
    sim.node.create_subscription(Odometry, '/localization/odometry', readings.append, 10)
    sim.wait(lambda d, _: d['reason'] == 'READY' and d['stop_confirmed'] == 'true', timeout=8)
    start = sim.ns
    sim.wait(lambda d, _: sim.ns - start >= 600_000_000 and readings and
             readings[-1].twist.twist.angular.z == .8 and sim.state.twist.angular.z == .8 and
             float(d['body_yaw_rate_rad_s']) == .8, wz=.8)
    lidar = readings[-1]
    assert lidar.child_frame_id == 'mlx_lidar'
    assert lidar.twist.twist.linear.y == pytest.approx(.24)
    assert lidar.pose.pose.position.y > .1
    state = sim.state
    assert state.run_target.value == RunTarget.SIM
    assert state.pose_validity.value == state.twist_validity.value == Validity.VALID
    assert state.pose.position.x == pytest.approx(12.) and state.pose.position.y == pytest.approx(0.)
    assert state.pose.orientation.z > .2
    assert state.twist.linear.x == state.twist.linear.y == 0.
    assert float(sim.diag['body_speed_mps']) == 0.
    assert sim.diag['reason'] == 'READY' and sim.diag['stop_confirmed'] == 'false'
    first_still = sim.ns + 20_000_000
    sim.wait(lambda d, _: d['stop_confirmed'] == 'true' and sim.state.twist.angular.z == 0.)
    assert int(sim.diag['ODOM_stamp_ns']) - first_still >= 500_000_000
    assert sim.diag['reason'] == 'READY' and float(sim.diag['body_yaw_rate_rad_s']) == 0.


def test_sensor_pose_must_match_body_transform_at_the_same_stamp(sim):
    sim.wait(lambda d, _: d['reason'] == 'READY' and d['stop_confirmed'] == 'true', timeout=8)

    def mismatch(d, _):
        return (d['reason'] == 'LOCALIZATION_MISMATCH' and
                sim.state.pose_validity.value == Validity.INVALID)

    sim.wait(mismatch, lidar_offset=10.)
    assert sim.diag['hold_cause'] == 'LOCALIZATION_MISMATCH'
    assert sim.diag['auto_eligible'] == sim.diag['teleop_eligible'] == 'false'
    sim.wait(lambda d, _: d['reason'] == 'HELD' and d['resume_eligible'] == 'true')
    sim.wait(mismatch, lidar_yaw=0.1)
    sim.wait(lambda d, _: d['reason'] == 'HELD')
    sim.wait(lambda d, _: d['reason'] == 'POSE_PAIR_STALE', lidar_delay_ns=1_000_000)
    assert sim.diag['LIDAR_POSE'] == sim.diag['BODY_TF'] == 'CURRENT'
    assert sim.diag['resume_eligible'] == 'false'


def test_clock_reset_drops_previous_measurements(sim):
    sim.wait(lambda d, _: d['reason'] == 'READY' and d['stop_confirmed'] == 'true', timeout=8)
    sim.ns = 0
    sim.publish['/clock'](Clock(clock=Time(nanoseconds=0).to_msg()))
    sim.wait(lambda d, _: d['held'] == 'true' and d['stop_confirmed'] == 'false', paused=True)
    assert sim.diag['hold_cause'] == 'CLOCK_REWOUND'
    sim.wait(lambda d, _: d['reason'] == 'HELD' and d['resume_eligible'] == 'true')
    assert sim.diag['auto_eligible'] == 'false'


def test_restarted_monitor_rejects_retained_gait(sim):
    sim.wait(lambda d, _: d['reason'] == 'READY', timeout=8)
    terminate(sim.process)
    # Leave the original transient-local gait writer and its last sample alive.
    sim.ns += 1_000_000_000
    sim.process = subprocess.Popen(sim.process.args)
    sim.wait(lambda d, _: d['reason'].startswith('LOCOMOTION_'), locomotion=False, timeout=8)
    sim.reasons.clear()
    sim.wait(lambda d, t: t > 0.6 and d['auto_eligible'] == 'false', locomotion=False)
    assert 'READY' not in sim.reasons
    sim.wait(lambda d, _: d['reason'] == 'READY')
