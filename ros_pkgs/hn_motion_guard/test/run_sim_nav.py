#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""ROS 2 Jazzy에서 SIM 발행기와 설치한 guard_monitor를 함께 점검합니다.

hn_interfaces와 hn_motion_guard를 빌드하고 install/setup.bash를 적용합니다.
SIM_ROOT에는 sim_nav.py와 hn_robot_state가 있는 소스 트리의 루트를 지정합니다.
저장소 루트에서 사용하지 않는 로컬 ROS 도메인으로 실행합니다.

    export PYTHONPATH="$SIM_ROOT/policies/route_walk:$SIM_ROOT/ros_pkgs/hn_robot_state:$PYTHONPATH"
    ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=87 python3 ros_pkgs/hn_motion_guard/test/run_sim_nav.py

50 Hz 합성 궤적과 가상 장치만 사용합니다. 물리 엔진, 정책 추론, 실기 또는 주행 명령은 사용하지 않습니다.
"""
import math
import time
from contextlib import ExitStack

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticArray
from hn_interfaces.msg import RobotState, RunTarget, Validity
from hn_robot_state import State, StateEstimator
from hn_robot_state.ros_node import StatusPublisher
from rclpy.qos import qos_profile_sensor_data
from sim_support import SimDevices, require_local_domain, start_monitor
from sim_nav import SimNav
from sim_ros import SimRos


def matches(values, robot, reason, x, vx):
    if values.get("reason") != reason:
        return False
    if values.get("auto_eligible") != str(reason == "READY").lower():
        return False
    if values.get("stop_confirmed") != str(vx == 0.0).lower():
        return False
    if values.get("resume_eligible") != str(reason == "HELD").lower():
        return False
    if robot is None or robot.run_target.value != RunTarget.SIM:
        return False
    if reason == "LOCOMOTION_UNSAFE":
        return not robot.ready_to_walk
    return (robot.pose_validity.value == robot.twist_validity.value == robot.battery_validity.value == Validity.VALID
            and math.isclose(robot.battery_ratio, 0.8, abs_tol=1e-5)
            and math.isclose(robot.twist.linear.x, vx, abs_tol=1e-5)
            and math.isclose(robot.pose.position.x, x, abs_tol=0.08))


def main():
    require_local_domain()
    with ExitStack() as stack:
        rclpy.init(args=[])
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("guard_sim_smoke", enable_rosout=False, start_parameter_services=False)
        stack.callback(node.destroy_node)
        latest = {}
        node.create_subscription(DiagnosticArray, "/sim/guard/diagnostics",
                                 lambda msg: latest.update(diag=msg), qos_profile_sensor_data)
        node.create_subscription(RobotState, "/sim/guard/robot_state",
                                 lambda msg: latest.update(robot=msg), qos_profile_sensor_data)
        devices = SimDevices(node)

        tick, x = 0, 0.0
        clock = SimRos(on_request=lambda *a, **kw: (False, "disabled"), sim_time=lambda: tick / 50, service=None)
        stack.callback(clock.close)
        # 가상 장착 오프셋으로 센서 위치를 몸체 위치로 복사하는 오류를 검출합니다.
        nav = SimNav(mount_pos=(0.2, 0.0, 0.1), mount_rot=np.eye(3))
        stack.callback(nav.close)
        status = StatusPublisher()
        stack.callback(status.close)
        estimator = StateEstimator()
        process = start_monitor(stack)

        # 몸체 높이를 정상값의 절반 미만으로 낮춰 실제 판정기에서 FALLEN을 발생시킵니다.
        # 자세가 회복되어도 자동으로 제어권을 돌려주면 안 됩니다.
        for label, expected, reason, vx, height in [
            ("initial", State.STANDING, "READY", 0.0, 0.30),
            ("moving", State.WALKING, "READY", 0.25, 0.30),
            ("stopped", State.STANDING, "READY", 0.0, 0.30),
            ("fallen", State.FALLEN, "LOCOMOTION_UNSAFE", 0.0, 0.08),
            ("recovered", State.STANDING, "HELD", 0.0, 0.30),
        ]:
            deadline = time.monotonic() + 10
            latest.clear()
            values, confirmations = {}, 0
            while time.monotonic() < deadline:
                if process.poll() is not None:
                    raise RuntimeError(f"guard_monitor exited with {process.returncode}")
                if node.count_publishers("/cmd_vel"):
                    raise RuntimeError("전용 도메인에서 /cmd_vel 발행자를 발견했습니다.")
                next_step = time.monotonic() + 0.02
                t = tick / 50
                clock.publish_clock(t)
                x += vx / 50
                velocity = (vx, 0.0, 0.0)
                report = estimator.update({"projected_gravity_b": (0, 0, -1), "base_lin_vel_b": velocity,
                                           "command": (0, 0, 0), "base_pos_z": height,
                                           "height_hits_z": np.zeros(estimator.cfg.scan_nx * estimator.cfg.scan_ny)}, t)
                status.publish(report)
                nav.publish_state(t, (x, 0, height), np.eye(3), velocity, (0, 0, 0))
                if tick % 5 == 0:
                    nav.publish_scan(t, np.array([[3.0, 0.0, 0.0]]), [True])
                    devices.publish(Time(sec=tick // 50, nanosec=tick % 50 * 20_000_000))
                tick += 1
                while (remaining := next_step - time.monotonic()) > 0:
                    rclpy.spin_once(node, timeout_sec=remaining)
                if report.state != expected:
                    latest.clear()
                    continue
                if not {"diag", "robot"} <= latest.keys():
                    continue
                diag = latest["diag"]
                values = {v.key: v.value for v in diag.status[0].values} if diag.status else {}
                ok = matches(values, latest["robot"], reason, x, vx)
                latest.clear()
                confirmations = confirmations + 1 if ok else 0
                if confirmations >= 2:
                    print(f"PASS {label} t={t:.2f}s {values['reason']} "
                          f"auto={values['auto_eligible']} stop={values.get('stop_confirmed')}", flush=True)
                    break
            else:
                raise RuntimeError(f"{label} timeout, estimator={report.state.name}, diagnostics={values}")


if __name__ == "__main__":
    main()
