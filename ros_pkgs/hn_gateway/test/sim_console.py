#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Local M8/M9/M24/M25/M26/M32/M33/M34/M35/M36/M42 web console and Nav2 trial in a fresh workspace."""
import argparse
from contextlib import ExitStack
import os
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
from sim_recorder import Recorder
from sim_support import require_local_domain, terminate


class RecordedGateway(SimGateway):
    """Observe the applied 50 Hz input, not just intermittent browser polls."""

    def __init__(self, patrol, world, stream):
        super().__init__(patrol, world, teleop=True)
        self.stream = stream

    def tick(self, dt):
        world, state = self.sim, self.patrol.state
        row = {k: state[k] for k in ("phase", "queue_state", "run_id", "item", "charge_id", "reason")}
        row.update(graph=self.driver.run, manual=self._manual.generation, owner=bool(self.token),
                   generation=self.driver.gen, goal=self.driver.goal and self.driver.goal["id"],
                   canceling=self.driver.canceling, deadline_ms=int(self.lease * 1000),
                   manual_until_ms=int(self.motion * 1000))
        super().tick(dt)
        row.update(step=world.steps, xy=[world.x, world.y], yaw=world.yaw, soc=world.devices.power.percentage,
                   velocity=world.commands[-1][1:], lease=world.last_lease, applied=world.lease_generation,
                   charging=world.charging, docked=world.docked, blocked=world.blocked_reason,
                   stopped=self.driver.diag.get("stop_confirmed") == "true")
        self.stream.submit(row)


def check_empty_domain():
    probe = rclpy.create_node("hn_sim_probe")
    try:
        end = time.monotonic() + 1.
        while time.monotonic() < end:
            rclpy.spin_once(probe, timeout_sec=.05)
            if probe.get_node_names() != [probe.get_name()] or probe.count_publishers("/cmd_vel"):
                raise RuntimeError("Web SIM requires an unused localhost ROS domain")
    finally:
        probe.destroy_node()


def run(args, stack):
    require_local_domain()
    recovery = args.m36 in ("recover", "mismatch", "survey")
    if args.m32 or args.m33 or args.m36:
        from m32_bundle import admit
        admit(args.root, args.nav2, args.bridge, args.work,
              m33=bool(args.m33), m35=bool(args.m35), m36=bool(args.m36))
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    stack.callback(rclpy.try_shutdown)
    check_empty_domain()
    if args.campus:
        from campus_runtime import CampusInputs
        recorded = args.m24 or args.m25 or args.m26 or args.m32 or args.m33 or args.m36
        inputs = CampusInputs.prepare(args.map, args.terrain, args.work, fault_trial=not (args.serve or recorded))
        campus = inputs.campus
        sensors = None
        if args.m24 or args.m25:
            stream = None if args.serve else stack.enter_context(Recorder(args.work/"ticks.jsonl"))
        if args.m36:
            from m36_plant import PatrolRig
            rig = PatrolRig
            if recovery:
                from m42_plant import RecoveryRig
                rig = RecoveryRig
            sensors = rig(stack, campus, args.m36, args.work, args.root, args.data, args.bridge,
                          record=not args.serve)
            stack.callback(sensors.save)
        if args.m33 and args.m33 != "corridor":
            from m33_plant import PilotRig
            sensors = PilotRig(stack, campus, args.m33, args.work, args.root, args.data,
                               args.bridge, record=not args.serve)
            stack.callback(sensors.save)
        if args.m32:
            from m32_plant import SystemRig
            sensors = SystemRig(stack, campus, args.m32, args.work, args.root, args.data,
                                args.bridge, record=not args.serve, m35=bool(args.m35))
            stack.callback(sensors.save)
        if args.m26:
            from integrated_plant import IntegratedRig, route
            sensors = IntegratedRig(stack, campus, args.m26, args.work, args.root, args.data,
                                    args.bridge, record=not args.serve and args.m26 != "soak")
            stack.callback(sensors.save)
        if args.m25:
            from sensor_plant import SensorRig
            sensors = SensorRig(campus, args.m25, stream)
        patrol_factory = Patrol
        if args.m36:
            from hn_patrol.sim_mission import drawn_patrol
            if not sensors.m35:
                raise ValueError("WRONG_ENVIRONMENT")
            patrol_factory = drawn_patrol
            if recovery:
                from functools import partial
                from hn_patrol.recovery import RecoveryPatrol
                from m42_plant import ANCHORS
                patrol_factory = partial(RecoveryPatrol, anchors=ANCHORS)
        elif args.m33:
            from hn_patrol.corridor import CorridorPatrol
            from hn_patrol.sim_mission import strip_patrol
            patrol_factory = CorridorPatrol if args.m33 == "corridor" else strip_patrol
        world = World(stack, None, args.nav2, args.work, live=True, campus_inputs=inputs, sensors=sensors,
                      patrol_factory=patrol_factory, persist=bool(args.m34 or args.m35 or args.m36))
        if args.m35 or args.m36:
            sensors.source["guard_run_id"] = world.driver.run
        patrol = world.driver.patrol
        if args.m36:
            from m36_routes import INITIAL_SOC
            world.devices.power.percentage = INITIAL_SOC
            world.charge_stalled = args.m36 == "stall"
        elif recorded:
            world.devices.power.percentage = .109 if args.m32 in ("complete", "stall") else .55
            world.charge_stalled = args.case == "stall" or args.m32 == "stall"
    else:
        campus = CampusMap.synthetic()
        patrol = Patrol(":memory:", campus, mode="SIM", web_nav2=True)
        stack.callback(patrol.close)
        world = World(stack, patrol, args.nav2, args.work, live=True)
    if args.m33 == "corridor":
        if args.serve:
            from m33_corridor import points, home
            saved = patrol.command("demo-route", "save", name="전정대 우회 시험", points=points(campus), home=home(campus))
            patrol.command("demo-approved", "approve", **saved)
    elif args.m36 and args.serve:
        # Provide exact panel locations without approving routes or arming jobs.
        for i, spec in enumerate(sensors.routes):
            patrol.command(f"demo-route-{i}", "save", **spec)
    elif args.m32 or args.m33:
        if args.serve:
            for i, points in enumerate(sensors.routes):
                saved = patrol.command(f"demo-route-{i}", "save", name=f"전정대 통합 순찰 {i+1}", points=points)
                patrol.command(f"demo-approved-{i}", "approve", **saved)
    elif args.m26:
        saved = patrol.command("demo-route", "save", name="전정대 1 m 왕복 (3D SIM)", points=route(campus))
        patrol.command("demo-approved", "approve", **saved)
    elif args.serve and not args.m36:
        names = ["전정대 한 바퀴 (예시)", "도서관 왕복 (예시)"] if args.campus else ["합성 평면 순찰"]
        for i, name in enumerate(names[:1] if args.m25 else names):
            route = patrol.command(f"demo-route-{i}", "save", name=name, points=campus.demo_points()[i])
            patrol.command(f"demo-approved-{i}", "approve", **route)
    stopped = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stopped.set())
    if args.m36 and not args.serve:
        # Keep Python's full-heap collection of the growing bus/physics trace
        # outside a bounded recording. Normal short-lived collections remain on.
        import gc
        stack.callback(gc.set_threshold, *gc.get_threshold())
        gc.collect()
        gc.set_threshold(*gc.get_threshold()[:2], 1_000_000)
    world.ready()
    if recovery:
        from hn_gateway.recovery_gateway import RecoveryGateway
        gateway = RecoveryGateway(patrol, world)
        patrol.control_version = "M42-MuJoCo-Campus-v3"
    elif args.m36:
        from hn_gateway.patrol_gateway import PatrolGateway
        gateway = PatrolGateway(patrol, world)
        patrol.control_version = "M36-MuJoCo-Campus-v3"
    elif args.m33:
        from hn_gateway.video_gateway import CorridorGateway, PilotGateway
        if args.m33 == "corridor":
            from m33_corridor import intrusion
            gateway = CorridorGateway(patrol, world, intrusion(campus))
        else:
            gateway = PilotGateway(patrol, world)
    elif args.m32:
        from hn_gateway.sensor_gateway import SystemGateway
        gateway = SystemGateway(patrol, world)
    elif args.m26 == "soak":
        from m26_load import LoadedGateway
        gateway = LoadedGateway(patrol, world)
    elif args.m26:
        from hn_gateway.sensor_gateway import IntegratedGateway
        gateway = IntegratedGateway(patrol, world)
    elif args.m25:
        from hn_gateway.sensor_gateway import SensorGateway
        gateway = SensorGateway(patrol, world)
    elif args.m24:
        if args.serve:
            gateway = SimGateway(patrol, world, teleop=True)
        else:
            gateway = RecordedGateway(patrol, world, stream)
        patrol.control_version = "M24-Web-Campus-v3"
    else:
        gateway = SimGateway(patrol, world)
    server = Server(gateway, campus, args.port if args.serve else 0, synthetic=not args.campus)
    stack.callback(server.server_close)
    url = f"http://127.0.0.1:{server.server_port}"
    print(f"HYPER SIM · ROS 2 Nav2 · {url}/", flush=True)
    if not args.serve:
        script = "campus_http_trial.py" if args.campus else "sim_http_trial.py"
        output = "campus_trial.json" if args.campus else "web_trial.json"
        extra = (["--map", inputs.directory, "--terrain", inputs.directory / "sim_nogo.yaml"]
                 if args.campus else [])
        if args.m24:
            script, output = "m24_http_trial.py", "m24.json"
            extra = ["--map", inputs.directory, "--case", args.case]
        if args.m25:
            script, output = "m25_http_trial.py", "m25.json"
            extra = ["--map", inputs.directory, "--case", args.m25]
        if args.m26:
            script, output = "m26_http_trial.py", "m26.json"
            extra = ["--case", args.m26]
        if args.m32:
            script, output = "m32_http_trial.py", "m32.json"
            extra = ["--map", inputs.directory, "--case", args.m32]
        if args.m33:
            script, output = "m33_http_trial.py", "m33.json"
            extra = ["--map", inputs.directory, "--case", args.m33]
        if args.m36:
            script, output = ("m42_http_trial.py", "m42.json") if recovery else ("m36_http_trial.py", "m36.json")
            extra = ["--map", inputs.directory, "--case", args.m36]
        if args.m26 == "soak":
            script, extra = "m26_load.py", []
        executable = sys.executable
        if args.remote:
            if not args.m36 or args.m36 not in ("patrol", "recover", "mismatch"):
                raise ValueError("WSS trial requires an integrated M36/M42 case")
            script = "m48_operator.py"
            if args.interrupt:
                expected = "recover" if args.interrupt == "position" else "patrol"
                if args.m36 != expected:
                    raise ValueError("incorrect interruption scenario")
                extra += ["--fault", args.interrupt]
            executable = os.getenv("HN_CLOUD_PYTHON") or os.getenv("HN_ACTOR_PYTHON") or executable
        trial = subprocess.Popen([executable, "-B", Path(__file__).with_name(script),
                                  "--url", url, "--output", args.work / output, *extra])
        stack.callback(terminate, trial)
        def watch():
            try:
                timeout = 250 if args.m26 or args.m32 or args.m33 else 170 if args.campus else 105
                trial.wait(timeout=1300 if args.m24 else 420 if args.m36 else timeout)
            finally:
                stopped.set()
        threading.Thread(target=watch, daemon=True).start()
    try:
        server.run(stopped)
    finally:
        gateway._disconnect()
        # Drain any outstanding action cancellation while this graph still exists.
        end = time.monotonic() + (10. if world.drive else 3.)
        while time.monotonic() < end:
            world.step(connected=False, app_deadline_ms=0)
            if world.drive:
                drive = world.drive
                if drive.event and drive.now - drive.event < 5_000_000:
                    continue
                veto = world.final_veto_shutdown()
                if veto is not None:
                    if veto["confirmed"]:
                        raise RuntimeError(f"SIM trial failed: {veto['reason']}, local stop confirmed, restart denied")
                    continue
                if drive.halt and not world.driver.canceling and not world.driver.motion.active:
                    # Shutdown after an unsupported stop is a failure record,
                    # never a motion-stopped or restart authorization.
                    break
                if world.fault_shutdown_confirmed():
                    raise RuntimeError(f"SIM trial failed: {drive.fault}, shutdown hold settled, restart denied")
                if world.sensor_stop_confirmed():
                    break
                continue
            if (world.sensor_stop_confirmed() if args.m25 else
                    not world.driver.canceling and not world.driver.motion.active and world.driver.observation().still):
                break
        else:
            raise RuntimeError("SIM shutdown stop unconfirmed")
    if not args.serve and trial.poll() != 0:
        raise SystemExit("SIM HTTP acceptance failed or interrupted")
    if args.m26 == "soak":
        gateway.finish(args.work)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interrupt", choices=("auto", "manual", "position"))
    parser.add_argument("--remote", action="store_true", help="Run the scripted operator via local TLS relay")
    parser.add_argument("--nav2", type=Path, required=True)
    parser.add_argument("--work", type=Path, required=True)
    data = Path.home() / "hypernova-data"
    parser.add_argument("--campus", action="store_true")
    parser.add_argument("--m24", action="store_true")
    parser.add_argument("--m25", choices=("patrol", "crossing", "localization", "scan", "frame"))
    parser.add_argument("--m26", choices=("patrol", "crossing", "scan", "crc", "crc_support", "soak"))
    parser.add_argument("--m32", choices=("complete", "stall", "crossing", "handoff", "crc", "mid", "blocked"))
    parser.add_argument("--m34", choices=("complete", "early", "frame", "scan", "disconnect", "crc"))
    parser.add_argument("--m35", choices=("handoff", "complete", "crc"))
    parser.add_argument("--m36", choices=("patrol", "blocked", "stall", "missing", "return", "serve",
                                            "recover", "mismatch", "survey"),
                        nargs="?", const="serve")
    parser.add_argument("--m33", choices=("pilot", "freeze", "disconnect", "corridor"))
    parser.add_argument("--root", type=Path)
    parser.add_argument("--bridge", type=Path)
    parser.add_argument("--data", type=Path, default=data)
    parser.add_argument("--case", choices=("complete", "stall", "handoff"))
    parser.add_argument("--map", type=Path, default=data / "nav2_v3")
    parser.add_argument("--terrain", type=Path, default=data / "pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml")
    parser.add_argument("--serve", action="store_true")
    parser.add_argument("--port", type=int, default=8796)
    args = parser.parse_args()
    if (args.interrupt and not args.remote) or (args.remote and (args.serve or not args.m36)):
        parser.error("interruptions require a scripted WSS 12-axis trial")
    if args.m36 and (not args.campus or args.m24 or args.m25 or args.m26 or args.m32 or args.m33
                     or args.m34 or args.m35 or not args.root or not args.bridge
                     or (args.m36 in ("serve", "survey")) != args.serve):
        parser.error("M36 requires a dedicated v3 SIM, root and bridge. Use --serve separately from recorded cases.")
    if args.m34 or args.m35:
        if args.m32 or args.serve or (args.m34 and args.m35):
            parser.error("M34 and M35 each require a dedicated recorded trial")
        # Reuse the system trial, operator API and persistent SIM database.
        args.m32 = args.m34 or args.m35
    if args.m33 and (not args.campus or args.m24 or args.m25 or args.m26 or args.m32
                     or not args.root or not args.bridge or (args.serve and args.m33 not in ("pilot", "corridor"))):
        parser.error("M33 requires a separate v3 campus SIM, root and bridge. Serve pilot or corridor only.")
    if args.m32 and (not args.campus or args.m24 or args.m25 or args.m26 or not args.root or not args.bridge
                     or (args.serve and args.m32 != "complete")):
        parser.error("M32 requires an isolated campus SIM and firmware bridge. Serve uses complete only.")
    if args.m26 and (not args.campus or args.m24 or args.m25 or not args.root or not args.bridge
                     or (args.serve and args.m26 != "patrol")):
        parser.error("M26 requires an isolated campus SIM and firmware bridge. Serve uses patrol only.")
    if args.m25 and (not args.campus or args.m24 or (args.serve and args.m25 != "patrol")):
        parser.error("M25 requires a separate campus SIM. Interactive mode uses the patrol profile.")
    if (args.m24 and (not args.campus or bool(args.case) == args.serve)) or (args.case and not args.m24):
        parser.error("M24 requires campus SIM and either --serve or a test case")
    if not __debug__ or not 0 <= args.port <= 65535:
        parser.error("enable assertions and choose a valid loopback port")
    with ExitStack() as stack:
        run(args, stack)
