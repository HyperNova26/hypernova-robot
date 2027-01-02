# SPDX-License-Identifier: Apache-2.0
"""Exercise the campus startup check with live Nav2 grids. Run via verify_campus.sh."""
from collections import deque
from contextlib import closing, ExitStack
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time
from xml.etree import ElementTree

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
import yaml

from hn_patrol.engine import Patrol
from hn_patrol.route import CampusMap, FRAME

GLOBAL = "/global_costmap/costmap"
TEST_POINT = (21.9, 184.4)
MISSING = {"no_keepout": "NAV2_KEEPOUT_MISMATCH", "no_terrain": "NAV2_SIM_NOGO_MISMATCH"}


def prepare(trial, directory, terrain):
    params = Path("ros_pkgs/hn_nav2_sim/config/nav2_params.yaml")
    if trial in MISSING:
        # Reuse the exact v3 snapshot used in the preceding web trial. Only
        # the Nav2 side loses a layer. Patrol must continue to require both.
        cfg = yaml.safe_load(params.read_bytes())
        cost = cfg["global_costmap"]["global_costmap"]["ros__parameters"]
        if trial == "no_keepout":
            del cost["filters"]
        else:
            cost["plugins"].remove("sim_nogo_layer")
        params = Path(f"{trial}_params.yaml")
        params.write_text(yaml.safe_dump(cfg, sort_keys=False))
        return CampusMap.load(directory, sim_nogo_yaml=terrain), params
    if trial == "positive":
        base = CampusMap.load(directory)
        if not base.free(*TEST_POINT):
            raise ValueError("expected the v3 demo destination to be on a safe road")
        u, v = base.world_to_pixel(TEST_POINT)
        z = np.zeros((base.height, base.width), np.float32)
        nogo = z.copy()
        nogo[-1 - v, u] = .1  # grid vertices start in the southwest
        np.savez_compressed("ground_grid.npz", z=z, nogo_z=nogo, res=base.resolution,
                            vertex_x0=base.origin[0] + .05, vertex_y0=base.origin[1] + .05)
        subprocess.run([sys.executable, "-B", "tools/map/sim_nogo_mask.py", "--grid",
                        "ground_grid.npz", "--out", str(terrain.parent)], check=True)
    else:
        # Same map and expected terrain. Only Nav2 loses the extra layer.
        cfg = yaml.safe_load(params.read_bytes())
        cfg["global_costmap"]["global_costmap"]["ros__parameters"]["plugins"].remove("sim_nogo_layer")
        params = Path("negative_params.yaml")
        params.write_text(yaml.safe_dump(cfg, sort_keys=False))
    return CampusMap.load(directory, sim_nogo_yaml=terrain), params


def start_servers(node, stack, campus, params, directory, terrain, use_terrain):
    servers = [("filter_mask_server", directory / "keepout_mask.yaml"), ("costmap_filter_info_server", None),
               ("planner_server", None)]
    if use_terrain:
        servers.append(("sim_nogo_server", terrain))
    servers.append(("map_server", directory / "map.yaml"))
    processes = {}

    def spin_until(ready, seconds=15):
        deadline = time.monotonic() + seconds
        while not ready():
            if time.monotonic() > deadline:
                raise TimeoutError("Nav2 lifecycle or grid timeout")
            rclpy.spin_once(node, timeout_sec=.02)
            for name, proc in processes.items():
                if proc.poll() is not None:
                    raise RuntimeError(f"{name} exited with {proc.returncode}")

    start = time.monotonic()
    spin_until(lambda: time.monotonic() - start > .5)
    if set(node.get_node_names()) != {node.get_name()}:
        raise RuntimeError("use an empty, isolated ROS domain")
    clock = node.create_publisher(Clock, "/clock", 1)

    def publish_clock():
        msg = Clock()
        msg.clock.sec, msg.clock.nanosec = divmod(int((time.monotonic() - start) * 1e9), 10**9)
        clock.publish(msg)

    node.create_timer(.02, publish_clock)
    static = node.create_publisher(TFMessage, "/tf_static", QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    tf = TransformStamped(child_frame_id="trunk")
    tf.header.frame_id = FRAME
    tf.transform.translation.x, tf.transform.translation.y = campus.station
    tf.transform.rotation.w = 1.
    static.publish(TFMessage(transforms=[tf]))
    for name, path in servers:
        pkg = "nav2_planner" if name == "planner_server" else "nav2_map_server"
        executable = Path(get_package_prefix(pkg)) / "lib" / pkg / ("map_server" if path else name)
        args = [executable, "--ros-args", "-r", "__node:=" + name, "--params-file", params]
        if path:
            args.extend(["-p", f"yaml_filename:={path}"])
        proc = processes[name] = subprocess.Popen(args)
        stack.callback(stop, proc)
    # Same activation order as hn_nav2_sim. No controller or behavior server.
    for name in processes:
        client = node.create_client(ChangeState, f"/{name}/change_state")
        spin_until(client.service_is_ready)
        for step in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            request = ChangeState.Request()
            request.transition.id = step
            future = client.call_async(request)
            spin_until(future.done)
            if not future.result().success:
                raise RuntimeError(f"{name} failed transition {step}")
    return spin_until


def stop(proc):
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(3)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def check(trial, campus, msg):
    cost = np.frombuffer(msg.data, dtype=np.int8).reshape(campus.height, campus.width)[::-1]
    u, v = campus.world_to_pixel(TEST_POINT)
    x, y = campus.world_to_pixel(campus.station)
    try:
        with closing(Patrol(":memory:", campus, mode="SIM", nav2_costmap=msg)) as patrol:
            evidence = patrol.nav2_check
    except ValueError as exc:
        expected = "NAV2_SIM_NOGO_MISMATCH" if trial == "negative" else MISSING.get(trial)
        if str(exc) != expected:
            raise
        evidence = dict(rejection=str(exc), map_version=campus.version,
                        costmap_sha256=hashlib.sha256(msg.data).hexdigest())
    else:
        if trial != "positive":
            raise AssertionError("incomplete Nav2 costmap unexpectedly admitted")
    if trial in MISSING:
        required = campus._keepout if trial == "no_terrain" else campus._terrain
        if not (cost[required] == 100).all() or not (cost[campus._grid < 90] == 100).all():
            raise ValueError("waiting for the other layers")
    if cost[y, x] != 0 or cost[v, u] != (100 if trial == "positive" else 0):
        raise ValueError("unexpected station or test cell")
    return dict(case=trial, terrain=int(cost[v, u]), station=int(cost[y, x]), frame=msg.header.frame_id,
                width=campus.width, height=campus.height, total_lethal=int(np.count_nonzero(cost == 100)),
                evidence=evidence)


def main(trial):
    if (trial not in ("positive", "negative", *MISSING) or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
            or int(os.getenv("ROS_DOMAIN_ID", "0")) <= 0 or os.getenv("ROS_STATIC_PEERS")):
        raise SystemExit("use verify_campus.sh in a dedicated local domain")
    if trial in MISSING:
        directory = Path.cwd() / "campus_v3"
        terrain = directory / "sim_nogo.yaml"
    else:
        directory = Path(os.getenv("HN_DATA_DIR", Path.home() / "hypernova-data")) / "nav2_v3"
        terrain = Path.cwd() / "terrain/sim_nogo.yaml"
    campus, params = prepare(trial, directory, terrain)
    with ExitStack() as stack:
        rclpy.init(args=[])
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("campus_" + trial)
        stack.callback(node.destroy_node)
        grids = deque(maxlen=1)
        node.create_subscription(OccupancyGrid, GLOBAL, lambda msg: grids.append(msg), 1)
        spin_until = start_servers(node, stack, campus, params, directory, terrain,
                                   use_terrain=trial in ("positive", "no_keepout"))
        grids.clear()
        deadline = time.monotonic() + 20
        while True:
            spin_until(lambda: bool(grids), deadline - time.monotonic())
            msg = grids.pop()
            if (msg.info.width, msg.info.height) != (campus.width, campus.height):
                continue  # initial grid before the static map is received
            writers = [p.node_name for p in node.get_publishers_info_by_topic(GLOBAL)]
            if writers != ["global_costmap"] or node.count_publishers("/cmd_vel"):
                raise RuntimeError("unexpected command or costmap writer")
            try:
                report = check(trial, campus, msg)
                break
            except ValueError as exc:
                print("Waiting for complete layers", exc)
        package = Path(get_package_share_directory("nav2_costmap_2d")) / "package.xml"
        source = directory / "SOURCE_COMMIT"
        report.update(source_commit=source.read_text().strip() if source.is_file() else None,
                      nav2=ElementTree.parse(package).findtext("version"), domain=node.context.get_domain_id(),
                      writers=writers, cmd_vel_writers=0, synthetic_terrain=trial not in MISSING)
        Path(trial + ".json").write_text(json.dumps(report, indent=2) + "\n")
        print("PASS", json.dumps(report))


if __name__ == "__main__":
    main(sys.argv[1])
