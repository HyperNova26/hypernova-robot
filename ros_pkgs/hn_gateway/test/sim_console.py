#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Local M8 web console and Nav2 trial. Launched by verify_sim.sh in a fresh workspace."""
import argparse
from contextlib import ExitStack
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.signals import SignalHandlerOptions

from hn_gateway.server import Server
from hn_gateway.sim_gateway import SimGateway
from hn_patrol.engine import Patrol
from hn_patrol.route import CampusMap
from planar_world import World
from sim_support import require_local_domain, terminate


def check_empty_domain():
    probe = rclpy.create_node("hn_m8_probe")
    try:
        end = time.monotonic() + 1.
        while time.monotonic() < end:
            rclpy.spin_once(probe, timeout_sec=.05)
            if probe.get_node_names() != [probe.get_name()] or probe.count_publishers("/cmd_vel"):
                raise RuntimeError("M8 requires an unused localhost ROS domain")
    finally:
        probe.destroy_node()


def run(args, stack):
    require_local_domain()
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    stack.callback(rclpy.try_shutdown)
    check_empty_domain()
    campus = CampusMap.synthetic()
    patrol = Patrol(":memory:", campus, mode="SIM", web_nav2=True)
    stack.callback(patrol.close)
    if args.serve:
        route = patrol.command("demo-route", "save", name="합성 평면 순찰", points=campus.demo_points()[0])
        patrol.command("demo-approved", "approve", **route)
    stopped = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stopped.set())
    world = World(stack, patrol, args.nav2, args.work, live=True)
    world.ready()
    gateway = SimGateway(patrol, world)
    server = Server(gateway, campus, args.port if args.serve else 0, synthetic=True)
    stack.callback(server.server_close)
    url = f"http://127.0.0.1:{server.server_port}"
    print(f"HYPER SIM · ROS 2 Nav2 · {url}/", flush=True)
    if not args.serve:
        trial = subprocess.Popen([sys.executable, "-B", str(Path(__file__).with_name("sim_http_trial.py")),
                                  "--url", url, "--output", str(args.work / "web_trial.json")])
        stack.callback(terminate, trial)
        def watch():
            try:
                trial.wait(timeout=105)
            finally:
                stopped.set()
        threading.Thread(target=watch, daemon=True).start()
    try:
        server.run(stopped)
    finally:
        gateway._disconnect()
        # Drain any outstanding action cancellation while this graph still exists.
        end = time.monotonic() + 3.
        while time.monotonic() < end:
            world.step(connected=False, app_deadline_ms=0)
            if not world.driver.canceling and not world.driver.motion.active and world.driver.observation().still:
                break
        else:
            raise RuntimeError("SIM shutdown stop unconfirmed")
    if not args.serve and trial.poll() != 0:
        raise SystemExit("SIM HTTP acceptance failed or interrupted")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nav2", type=Path, required=True)
    parser.add_argument("--work", type=Path, required=True)
    parser.add_argument("--serve", action="store_true")
    parser.add_argument("--port", type=int, default=8796)
    args = parser.parse_args()
    if not __debug__ or not 0 <= args.port <= 65535:
        parser.error("enable assertions and choose a valid loopback port")
    with ExitStack() as stack:
        run(args, stack)
