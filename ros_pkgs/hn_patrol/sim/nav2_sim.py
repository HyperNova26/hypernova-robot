# SPDX-License-Identifier: Apache-2.0
"""Jazzy FollowPath and recovery servers for the planar and gait trials."""
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix
import yaml

from hn_patrol.approach import CAMPUS_CHECKER, TRACKING_RADIUS_M
from sim_support import require_local_domain, terminate


def launch(stack, params, scratch, run_id, *, managed_shutdown=False, campus_dir=None, gait=False, crossing=False,
           tracking="reference", reversible=False, recovery_fd=None, turn_first=False):
    require_local_domain()
    if recovery_fd is not None and (type(recovery_fd) is not int or not 3 <= recovery_fd < 2**31):
        raise ValueError("invalid SIM recovery descriptor")
    if tracking not in ("reference", "margin") or (tracking == "margin" and not gait):
        raise ValueError("M12 tracking requires the isolated campus gait rig")
    # Keep pinned HYPER geometry, LiDAR and RPP. Even with a global costmap,
    # the approved, ordered path comes from Patrol, never from a free-space shortcut.
    cfg = yaml.safe_load(params.read_text(encoding="utf-8"))
    controller = cfg["controller_server"]["ros__parameters"]
    controller["enable_stamped_cmd_vel"] = True
    controller["general_goal_checker"].update(xy_goal_tolerance=.065, yaw_goal_tolerance=.12)
    controller["FollowPath"].update(desired_linear_vel=.45, lookahead_dist=.65,
                                     min_approach_linear_velocity=.30 if gait else .14,
                                     rotate_to_heading_min_angle=.18)
    if turn_first and reversible:
        raise ValueError("choose one integrated path follower")
    if turn_first:
        from sim_records.route_odometry import TOPIC
        controller["odom_topic"] = TOPIC
    if reversible or turn_first:
        if not crossing or not campus_dir or gait:
            raise ValueError("integrated tracking requires the campus sensor SIM")
        # A bidirectional strip may back up. On a multi-leg campus route
        # the forward and reverse signs cannot change within a single grant.
        controller["FollowPath"].update(use_rotate_to_heading=turn_first, allow_reversing=reversible,
                                         approach_velocity_scaling_dist=1.1, min_approach_linear_velocity=.04)
        controller["goal_checker_plugins"].append("gait_position_checker")
        controller["gait_position_checker"] = dict(controller["general_goal_checker"],
                                                   xy_goal_tolerance=.095, yaw_goal_tolerance=3.142)
        # End tracking before RPP chases the endpoint in the opposite direction.
        # Patrol still requires a terminal result, measured stop and a fresh pose.
        controller["goal_checker_plugins"].append(CAMPUS_CHECKER)
        controller[CAMPUS_CHECKER] = dict(controller["gait_position_checker"],
                                          xy_goal_tolerance=TRACKING_RADIUS_M)
    if gait or turn_first:
        # Both profiles can explicitly pivot on a leg. Count measured pose
        # progress during the same 15 s window used for translation.
        controller["progress_checker"].update(plugin="nav2_controller::PoseProgressChecker",
                                              required_movement_angle=.30)
    if gait:
        # The approved 2D path has z=0. Transforming it into a pitched trunk
        # high above the map would shift its XY targets by metres.
        for name in ("local_costmap", "global_costmap"):
            cfg[name][name]["ros__parameters"]["robot_base_frame"] = "hn_nav_base"
        for name in ("behavior_server", "bt_navigator"):
            cfg[name]["ros__parameters"]["robot_base_frame"] = "hn_nav_base"
        # The walking actor stalls on slow terminal approaches. Leave 8 cm
        # inside the 20 cm visit radius for settling. Only yaw-free goals may
        # use this checker. Patrol still rechecks the measured stop and pose.
        controller["goal_checker_plugins"].append("gait_position_checker")
        controller["gait_position_checker"] = dict(controller["general_goal_checker"],
                                                   xy_goal_tolerance=.12, yaw_goal_tolerance=3.142)
        if tracking == "margin":
            # M12 comparison, SIM only. Reduce approach error and time spent
            # slipping during a pivot. The RPP acceleration parameter bounds
            # changes from measured body yaw rate, not individual motor rates.
            controller["gait_position_checker"]["xy_goal_tolerance"] = .105
            controller["FollowPath"].update(rotate_to_heading_min_angle=.155,
                                             rotate_to_heading_angular_vel=.92,
                                             max_angular_accel=32.)
    if crossing:
        # Obstacle-only returns cannot trace free space through a vacated
        # crossing. Mark with obstacle points, clear with the full visible rays.
        for name in ("local_costmap", "global_costmap"):
            layer = cfg[name][name]["ros__parameters"]["obstacle_layer"]
            layer["observation_sources"] = "lidar visible"
            layer["lidar"].update(clearing=False, obstacle_max_range=3.)
            layer["visible"] = dict(layer["lidar"], topic="/lidar/points", marking=False,
                                    clearing=True, raytrace_max_range=3.)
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
    config = "m11_crossing" if crossing else "m10" if gait else "m9" if campus_dir else "m5"
    param_file = scratch / f"nav2_{config}.yaml"
    param_file.write_text(yaml.safe_dump(cfg, sort_keys=False), encoding="utf-8")
    processes = {}

    def start(package, name, *args, key=None):
        path = Path(get_package_prefix(package)) / "lib" / package / name
        # In the live console Ctrl+C must reach the parent first, so it can
        # revoke the lease and drain the goal before terminating the graph.
        options = {}
        if name == "guard_monitor" and recovery_fd is not None:
            args = (*args, "-p", f"recovery_fd:={recovery_fd}")
            options["pass_fds"] = (recovery_fd,)
        p = subprocess.Popen([str(path), "--ros-args", *args], start_new_session=managed_shutdown, **options)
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
