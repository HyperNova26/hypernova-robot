# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""시뮬레이터(tools/demo/run_route.sh NAV=1)와 연결하는 Nav2(G-009).

  ros2 launch hn_nav2_sim sim_nav2.launch.py [map_dir:=<map.yaml·keepout_mask.yaml 폴더>] [check:=true]

노드는 모두 autostart 없이 뜨고, hn_nav2_sim bringup이 순서대로 켭니다(필터 → costmap → 시뮬레이터 이동 금지 층·map_server).
그 뒤 금지 구역·지도 밖이 global costmap에서 100% 통행 불가인지 검사하고, 실패하면 launch 전체를 내립니다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

PKG = "hn_nav2_sim"
# 지도·금지 구역(S-017, PR #29). 저장소를 컨테이너에 마운트한 경로 기준입니다.
DEFAULT_MAP_DIR = "/workspace/hypernova/sim_scenes/pair360_v3/nav2"
# 시뮬레이터 이동 금지 층(Git 밖, tools/map/sim_nogo_mask.py로 만듦). 컨테이너의 데이터 폴더(/data) 기준입니다.
DEFAULT_SIM_NOGO = "/data/pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml"


def generate_launch_description():
    params = LaunchConfiguration("params_file")
    map_dir = LaunchConfiguration("map_dir")
    common = [params, {"use_sim_time": True}]

    def nav_node(package, executable, name, extra=None):
        return Node(package=package, executable=executable, name=name, output="screen", parameters=common + (extra or []))

    bringup = Node(package=PKG, executable="bringup", name="hn_nav2_bringup", output="screen",
                   parameters=[{"use_sim_time": True, "check": LaunchConfiguration("check")}])
    return LaunchDescription([
        DeclareLaunchArgument("map_dir", default_value=DEFAULT_MAP_DIR, description="map.yaml과 keepout_mask.yaml이 있는 폴더"),
        DeclareLaunchArgument("params_file", default_value=os.path.join(get_package_share_directory(PKG), "config", "nav2_params.yaml")),
        DeclareLaunchArgument("check", default_value="true", description="기동 뒤 금지 구역 100% 통행 불가 검사"),
        DeclareLaunchArgument("sim_nogo_yaml", default_value=DEFAULT_SIM_NOGO, description="시뮬레이터 이동 금지 층(tools/map/sim_nogo_mask.py)"),
        nav_node("nav2_map_server", "map_server", "filter_mask_server",
                 [{"yaml_filename": PathJoinSubstitution([map_dir, "keepout_mask.yaml"])}]),
        nav_node("nav2_map_server", "costmap_filter_info_server", "costmap_filter_info_server"),
        nav_node("nav2_controller", "controller_server", "controller_server"),
        nav_node("nav2_planner", "planner_server", "planner_server"),
        nav_node("nav2_behaviors", "behavior_server", "behavior_server"),
        nav_node("nav2_bt_navigator", "bt_navigator", "bt_navigator"),
        nav_node("nav2_waypoint_follower", "waypoint_follower", "waypoint_follower"),
        nav_node("nav2_map_server", "map_server", "sim_nogo_server", [{"yaml_filename": LaunchConfiguration("sim_nogo_yaml")}]),
        nav_node("nav2_map_server", "map_server", "map_server",
                 [{"yaml_filename": PathJoinSubstitution([map_dir, "map.yaml"])}]),
        nav_node("nav2_lifecycle_manager", "lifecycle_manager", "lifecycle_manager_filters"),
        nav_node("nav2_lifecycle_manager", "lifecycle_manager", "lifecycle_manager_navigation"),
        nav_node("nav2_lifecycle_manager", "lifecycle_manager", "lifecycle_manager_map"),
        bringup,
        RegisterEventHandler(OnProcessExit(target_action=bringup, on_exit=lambda event, ctx: (
            [LogInfo(msg="[NAV2] 기동 순서나 금지 구역 검사가 실패해 Nav2를 내립니다"), EmitEvent(event=Shutdown(reason="hn_nav2_sim bringup 실패"))]
            if event.returncode != 0 else []))),
    ])
