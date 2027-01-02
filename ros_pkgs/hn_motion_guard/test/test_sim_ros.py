# SPDX-License-Identifier: Apache-2.0
"""격리된 ROS 2 그래프에서 M1 감시 노드의 판정과 읽기 전용 경계를 시험합니다."""

import os
from pathlib import Path
import subprocess
import sys

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from hn_interfaces.msg import RunTarget, Validity
from nav_msgs.msg import Odometry
from rclpy.time import Time
from rosgraph_msgs.msg import Clock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim"))
from guard_graph import Sim
from sim_support import SIM_AXES, terminate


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
