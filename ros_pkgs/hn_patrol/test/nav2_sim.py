# SPDX-License-Identifier: Apache-2.0
"""Jazzy FollowPath and recovery servers for a synthetic, obstacle-free SIM trial."""
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix
import yaml

from sim_support import require_local_domain, terminate


def launch(stack, params, scratch, run_id, *, managed_shutdown=False):
    require_local_domain()
    # Keep pinned HYPER geometry, LiDAR and RPP. Only the local costmap is used:
    # the approved, ordered path comes from Patrol, never from a free-space shortcut.
    cfg = yaml.safe_load(params.read_text(encoding="utf-8"))
    controller = cfg["controller_server"]["ros__parameters"]
    controller["enable_stamped_cmd_vel"] = True
    controller["general_goal_checker"].update(xy_goal_tolerance=.065, yaw_goal_tolerance=.12)
    controller["FollowPath"].update(desired_linear_vel=.45, lookahead_dist=.65,
                                     min_approach_linear_velocity=.14, rotate_to_heading_min_angle=.18)
    cfg["behavior_server"]["ros__parameters"]["enable_stamped_cmd_vel"] = True
    cfg["lifecycle_manager"] = {"ros__parameters": {
        "use_sim_time": True, "autostart": True, "node_names": ["controller_server", "behavior_server"]}}
    param_file = scratch / "nav2_m5.yaml"
    param_file.write_text(yaml.safe_dump(cfg, sort_keys=False), encoding="utf-8")
    processes = {}

    def start(package, name, *args):
        path = Path(get_package_prefix(package)) / "lib" / package / name
        # In the live console Ctrl+C must reach the parent first, so it can
        # revoke the lease and drain the goal before terminating the graph.
        p = subprocess.Popen([str(path), "--ros-args", *args], start_new_session=managed_shutdown)
        stack.callback(terminate, p)
        processes[name] = p

    start("hn_motion_guard", "guard_monitor", "-r", "__node:=guard_monitor")
    start("hn_motion_guard", "guard_nav", "-p", f"run_id:={run_id}")
    common = ["--params-file", str(param_file)]
    start("nav2_controller", "controller_server", *common, "-r", "cmd_vel:=/cmd_vel_nav")
    start("nav2_behaviors", "behavior_server", *common, "-r", "cmd_vel:=/cmd_vel_recovery")
    start("nav2_lifecycle_manager", "lifecycle_manager", *common, "-r", "__node:=lifecycle_manager")
    return processes
