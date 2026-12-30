# SPDX-License-Identifier: Apache-2.0
"""Jazzy FollowPath and recovery servers for the synthetic and campus planar trials."""
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix
import yaml

from sim_support import require_local_domain, terminate


def launch(stack, params, scratch, run_id, *, managed_shutdown=False, campus_dir=None, gait=False):
    require_local_domain()
    # Keep pinned HYPER geometry, LiDAR and RPP. Even with a global costmap,
    # the approved, ordered path comes from Patrol, never from a free-space shortcut.
    cfg = yaml.safe_load(params.read_text(encoding="utf-8"))
    controller = cfg["controller_server"]["ros__parameters"]
    controller["enable_stamped_cmd_vel"] = True
    controller["general_goal_checker"].update(xy_goal_tolerance=.065, yaw_goal_tolerance=.12)
    controller["FollowPath"].update(desired_linear_vel=.45, lookahead_dist=.65,
                                     min_approach_linear_velocity=.30 if gait else .14,
                                     rotate_to_heading_min_angle=.18)
    if gait:
        # The walking actor stalls on slow terminal approaches. Leave 8 cm
        # inside the 20 cm visit radius for settling. Only yaw-free goals may
        # use this checker. Patrol still rechecks the measured stop and pose.
        controller["goal_checker_plugins"].append("gait_position_checker")
        controller["gait_position_checker"] = dict(controller["general_goal_checker"],
                                                   xy_goal_tolerance=.12, yaw_goal_tolerance=3.142)
    cfg["behavior_server"]["ros__parameters"]["enable_stamped_cmd_vel"] = True
    names = ["controller_server", "behavior_server"]
    maps = {}
    if campus_dir:
        maps = {"filter_mask_server": "keepout_mask.yaml", "sim_nogo_server": "sim_nogo.yaml",
                "map_server": "map.yaml"}
        for name, filename in maps.items():
            cfg[name]["ros__parameters"]["yaml_filename"] = str(campus_dir / filename)
        # Activate filter publishers before costmaps, then the extra and base maps.
        names = ["filter_mask_server", "costmap_filter_info_server", "planner_server",
                 *names, "sim_nogo_server", "map_server"]
    cfg["lifecycle_manager"] = {"ros__parameters": {
        "use_sim_time": True, "autostart": True, "node_names": names}}
    param_file = scratch / ("nav2_m10.yaml" if gait else "nav2_m9.yaml" if campus_dir else "nav2_m5.yaml")
    param_file.write_text(yaml.safe_dump(cfg, sort_keys=False), encoding="utf-8")
    processes = {}

    def start(package, name, *args, key=None):
        path = Path(get_package_prefix(package)) / "lib" / package / name
        # In the live console Ctrl+C must reach the parent first, so it can
        # revoke the lease and drain the goal before terminating the graph.
        p = subprocess.Popen([str(path), "--ros-args", *args], start_new_session=managed_shutdown)
        stack.callback(terminate, p)
        processes[key or name] = p

    start("hn_motion_guard", "guard_monitor", "-r", "__node:=guard_monitor")
    start("hn_motion_guard", "guard_nav", "-p", f"run_id:={run_id}")
    common = ["--params-file", str(param_file)]
    if campus_dir:
        for name in maps:
            start("nav2_map_server", "map_server", *common, "-r", f"__node:={name}", key=name)
        start("nav2_map_server", "costmap_filter_info_server", *common)
        start("nav2_planner", "planner_server", *common)
    start("nav2_controller", "controller_server", *common, "-r", "cmd_vel:=/cmd_vel_nav")
    start("nav2_behaviors", "behavior_server", *common, "-r", "cmd_vel:=/cmd_vel_recovery")
    start("nav2_lifecycle_manager", "lifecycle_manager", *common, "-r", "__node:=lifecycle_manager")
    return processes
