#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Exercise the built SIM guard on an empty local Fast DDS domain with zero velocity only."""
from contextlib import ExitStack
import json
import os
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from hn_sim_interfaces.msg import GuardAssessment, Motion, Request
import rclpy

from fastdds_trial import check_environment
from sim_console import check_empty_domain
from sim_support import SimDevices, terminate


def ms():
    return time.monotonic_ns() // 1_000_000


def check(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def probe(stack):
    check_environment("sync", os.environ)
    rclpy.init(args=[])
    stack.callback(rclpy.try_shutdown)
    check_empty_domain()

    def node(name):
        n = rclpy.create_node(name, enable_rosout=False, start_parameter_services=False)
        stack.callback(n.destroy_node)
        return n

    monitor, host, receiver = node("guard_monitor"), node("hn_patrol"), node("hn_sim_nav")
    devices = SimDevices(host)
    devices.latch_emergency()
    check(devices.fault.emergency and not any(devices.fault.motor_fault_codes), "fabricated axis fault")
    devices.fault.motor_fault_codes[3] = 7
    devices.latch_emergency()
    check(list(devices.fault.motor_fault_codes) == [0]*3 + [7] + [0]*8, "lost existing motor fault")
    health = monitor.create_publisher(GuardAssessment, "/sim/guard/assessment", 1)
    text = monitor.create_publisher(DiagnosticArray, "/sim/guard/diagnostics", 1)
    requests = host.create_publisher(Request, "/sim/m5/request", 32)
    velocities, decisions = [], []
    receiver.create_subscription(Twist, "/cmd_vel", velocities.append, 1)
    receiver.create_subscription(Motion, "/sim/m5/decision", decisions.append, 10)
    binary = Path(get_package_prefix("hn_motion_guard")) / "lib/hn_motion_guard/guard_nav"
    gate = subprocess.Popen([str(binary), "--ros-args", "-p", "run_id:=38"])
    stack.callback(terminate, gate)

    def wait(predicate, limit_ms=1000):
        until = ms() + limit_ms
        while not predicate():
            if gate.poll() is not None or ms() >= until:
                raise RuntimeError(f"guard timeout, {set((d.generation, d.reason) for d in decisions)}")
            rclpy.spin_once(receiver, timeout_sec=.005)

    wait(lambda: decisions and velocities and health.get_subscription_count() == 1
         and requests.get_subscription_count() == 1, 4000)
    # Participant matching can precede discovery of endpoint ownership.
    wait(lambda: len(decisions) >= 30, 2000)
    for topic, owner in (("/sim/guard/assessment", "guard_monitor"), ("/sim/m5/request", "hn_patrol")):
        check([(i.node_namespace, i.node_name) for i in receiver.get_publishers_info_by_topic(topic)]
              == [("/", owner)], f"unexpected writer on {topic}")
    check(text.get_subscription_count() == 0, "guard subscribes to display text")
    values = dict(reason="READY", assessed_steady_ms=str(ms()), auto_eligible="true", stop_confirmed="true")
    status = DiagnosticStatus(level=DiagnosticStatus.OK, name="hn_motion_guard/M1", hardware_id="SIM", message="READY",
                              values=[KeyValue(key=k, value=v) for k, v in values.items()])
    diag = DiagnosticArray(status=[status])
    diag.header.stamp.nanosec = 10_000_000
    text.publish(diag)

    def acquire(gen):
        requests.publish(Request(run_id=38, generation=gen, seq=gen, issued_ms=ms(), kind=Request.ACQUIRE_TELEOP))

    acquire(1)
    start = len(decisions)
    wait(lambda: len(decisions) >= start + 3)
    check(all(d.mode == Motion.NONE for d in decisions), "diagnostics granted authority")
    outcomes = {}
    for gen, fault in enumerate(("version", "estop", "held", "one_mode", "clock", "old", "future", "frozen"), 2):
        def publish(**overrides):
            values = dict(version=1, sim_time_ns=gen * 100_000_000, assessed_steady_ms=ms(),
                          auto_eligible=True, teleop_eligible=True, stop_confirmed=True, reason="display")
            health.publish(GuardAssessment(**(values | overrides)))

        publish()
        first = len(decisions)
        wait(lambda: len(decisions) > first)
        acquire(gen)
        wait(lambda: decisions[-1].generation == gen and decisions[-1].mode == Motion.TELEOP)
        check(decisions[-1].reason == "WAIT_APP", "unexpected motion")
        veto = dict(version=dict(version=2), estop=dict(estop_latched=True), held=dict(held=True),
                    one_mode=dict(auto_eligible=False), clock=dict(sim_time_ns=1),
                    old=dict(assessed_steady_ms=ms()-120), future=dict(assessed_steady_ms=ms()+500),
                    frozen={})[fault]
        # A fresh READY label cannot rescue either a veto or a non-advancing clock.
        publish(reason="READY", **veto)
        wait(lambda: decisions[-1].mode == Motion.NONE)
        result = decisions[-1].reason
        check(result == ("HEALTH_STALE" if fault == "frozen" else "HEALTH_UNSAFE"), (fault, result))
        outcomes[fault] = result

    check(all(v == Twist() for v in velocities) and all(d.run_id == 38 and not d.active for d in decisions),
          "nonzero or active decision")
    return dict(simulation_only=True, hardware_approved=False, diagnostic_grants=0, nonzero=0, if07_preserved=True,
                outcomes=outcomes, decisions=len(decisions), velocity_samples=len(velocities))


if __name__ == "__main__":
    with ExitStack() as stack:
        print(json.dumps(probe(stack), indent=2))
