# SPDX-License-Identifier: Apache-2.0
"""로컬 SIM 검증용 모니터와 가상 장치입니다. 동작 명령을 발행하지 않습니다."""
import os
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix
from hn_interfaces.msg import DeviceFault
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState


def require_local_domain():
    domain = os.getenv("ROS_DOMAIN_ID", "")
    if os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST" or not domain.isdecimal() or int(domain) == 0:
        raise SystemExit("ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST와 0이 아닌 전용 ROS_DOMAIN_ID가 필요합니다.")
    if os.getenv("ROS_STATIC_PEERS"):
        raise SystemExit("전용 로컬 시험에서는 ROS_STATIC_PEERS를 비워 주십시오.")


def terminate(process):
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def start_monitor(stack):
    monitor = Path(get_package_prefix("hn_motion_guard")) / "lib/hn_motion_guard/guard_monitor"
    process = subprocess.Popen([str(monitor)])
    stack.callback(terminate, process)
    return process


SIM_AXES = [f"{leg}_{part}_joint" for leg in ("FL", "FR", "RL", "RR")
            for part in ("hip", "thigh", "calf")]


class SimDevices:
    """SimNav 자체에 없는 두 입력만 보냅니다. 축과 잔량은 시험용입니다."""

    def __init__(self, node):
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.device = node.create_publisher(DeviceFault, "/sw/device/fault", qos)
        self.battery = node.create_publisher(BatteryState, "/sw/device/battery", qos)
        self.fault = DeviceFault(mcu_link=DeviceFault.LINK_CONNECTED, joint_names=SIM_AXES, motor_fault_codes=[0] * len(SIM_AXES))
        self.power = BatteryState(present=True, percentage=0.8)
        self.fault.header.frame_id = self.power.header.frame_id = "trunk"

    def latch_emergency(self):
        # IF-07 motor codes are populated only from actual motor reports.
        # A host or bus stop must not invent, replace or clear an axis code.
        self.fault.emergency = True

    def publish(self, stamp):
        self.fault.header.stamp = self.power.header.stamp = stamp
        self.device.publish(self.fault)
        self.battery.publish(self.power)
