# SPDX-License-Identifier: Apache-2.0
"""Separate RPP body-rate estimate for the 3 Hz CampusTrot simulation."""
from collections import deque
import math

# PhysicalSensors reports a displacement per 20 ms interval. One whole cycle
# has 16 full samples and 2/3 of the previous sample at 50 Hz.
STEP_NS = 20_000_000
SAMPLES, FRACTION = divmod(50, 3)
TOPIC = "/sim/route12/controller_odom"


class BodyRate:
    def __init__(self):
        self.previous = None
        self.rates = deque(maxlen=SAMPLES+1)

    def update(self, stamp_ns, yaw_rate):
        if not math.isfinite(yaw_rate) or stamp_ns < 0:
            raise ValueError("invalid controller odometry")
        if self.previous is not None and stamp_ns != self.previous + STEP_NS:
            self.rates.clear()
        self.previous = stamp_ns
        self.rates.append(yaw_rate)
        if len(self.rates) <= SAMPLES:
            return sum(self.rates) / len(self.rates)
        return (3 * sum(self.rates) - (3 - FRACTION) * self.rates[0]) / 50


def install(node):
    from nav_msgs.msg import Odometry

    rate = BodyRate()
    output = node.create_publisher(Odometry, TOPIC, 1)

    def body_rate(msg):
        if msg.header.frame_id != "odom" or msg.child_frame_id != "trunk":
            raise ValueError("invalid controller odometry frame")
        stamp = msg.header.stamp
        # This subscription owns its message. Retain the stamp, pose and
        # all other measurements. Guard and M1 subscribe to the original data.
        rotation = msg.twist.twist.angular
        rotation.z = rate.update(stamp.sec * 10**9 + stamp.nanosec, rotation.z)
        output.publish(msg)

    node.create_subscription(Odometry, "/odom", body_rate, 10)
