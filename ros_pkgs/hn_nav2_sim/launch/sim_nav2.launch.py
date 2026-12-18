# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""시뮬레이터(tools/demo/run_route.sh NAV=1)와 연결하는 Nav2(G-009).

  ros2 launch hn_nav2_sim sim_nav2.launch.py [map:=latest|v4|v3] [map_dir:=<map.yaml·keepout_mask.yaml 폴더>] [check:=true] [rviz:=false]

지도는 sim_scenes/maps.json(지도 목록)에서 이름으로 고릅니다(map:=, 기본 latest). map_dir:=, sim_nogo_yaml:=을 주면 목록보다 우선합니다.
목록 위치는 maps_file:=(기본 $HN_MAPS_FILE 또는 /workspace/hypernova/sim_scenes/maps.json), 데이터 폴더는 컨테이너의 /data입니다.

노드는 모두 autostart 없이 뜨고, hn_nav2_sim bringup이 순서대로 켭니다(필터 → costmap → 시뮬레이터 이동 금지 층·map_server).
그 뒤 금지 구역·지도 밖이 global costmap에서 100% 통행 불가인지 검사하고, 실패하면 launch 전체를 내립니다.
RViz(config/sim_nav2.rviz)를 시뮬레이션 시간으로 같이 띄웁니다(기본, 창이 없는 곳에서는 rviz:=false). RViz를 닫아도 Nav2는 계속 돕니다.
"""
import json
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction, RegisterEventHandler, SetLaunchConfiguration
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

PKG = "hn_nav2_sim"
REPO_CTR = os.environ.get("HN_REPO_CTR", "/workspace/hypernova")
DATA_CTR = os.environ.get("HN_DATA_CTR", "/data")
DEFAULT_MAPS_FILE = os.environ.get("HN_MAPS_FILE", os.path.join(REPO_CTR, "sim_scenes", "maps.json"))


def resolve_map(maps_file, name, repo_root=REPO_CTR, data_root=DATA_CTR):
    """sim_scenes/maps.json에서 지도 이름(latest 포함)을 (이름, nav2 폴더, 이동 금지 층 yaml)로 바꿉니다. 형식은 tools/map/maps.py와 같습니다."""
    with open(maps_file, encoding="utf-8") as f:
        reg = json.load(f)
    key = reg["latest"] if name in ("", "latest") else name
    if key not in reg["maps"]:
        raise RuntimeError(f"[NAV2] 지도 '{name}'이(가) {maps_file}에 없습니다. 있는 것: latest, {', '.join(reg['maps'])}")
    entry = reg["maps"][key]

    def expand(value):
        for prefix, root in (("repo:", repo_root), ("data:", data_root)):
            if value.startswith(prefix):
                return os.path.join(root, value[len(prefix):])
        return value

    if not entry.get("nav2_dir"):
        raise RuntimeError(f"[NAV2] 지도 '{key}'에는 Nav2 지도(nav2_dir)가 없습니다")
    return key, expand(entry["nav2_dir"]), expand(entry.get("sim_nogo", ""))


def _resolve_and_check(context):
    """지도 이름을 경로로 바꾸고, 파일이 없으면 노드를 띄우기 전에 무엇을 준비할지 알리고 멈춥니다(map_server는 파일이 없으면 기동 단계에서 멈춰 bringup이 오래 기다림)."""
    map_dir = LaunchConfiguration("map_dir").perform(context)
    sim_nogo = LaunchConfiguration("sim_nogo_yaml").perform(context)
    name = LaunchConfiguration("map").perform(context)
    key, reg_dir, reg_nogo = resolve_map(LaunchConfiguration("maps_file").perform(context), name)
    map_dir, sim_nogo = map_dir or reg_dir, sim_nogo or reg_nogo
    files = [os.path.join(map_dir, "map.yaml"), os.path.join(map_dir, "keepout_mask.yaml"), sim_nogo]
    missing = [f for f in files if not os.path.isfile(f)]
    if missing:
        raise RuntimeError(f"[NAV2] 지도 {key}의 파일이 없습니다: {', '.join(missing)}. "
                           "sim_scenes/maps.json의 build_hint대로 만들거나, map:=로 다른 버전을, map_dir:=, sim_nogo_yaml:=로 다른 위치를 줍니다")
    return [LogInfo(msg=f"[NAV2] 지도 {key}: {map_dir}"),
            SetLaunchConfiguration("map_dir", map_dir), SetLaunchConfiguration("sim_nogo_yaml", sim_nogo)]


def generate_launch_description():
    share = get_package_share_directory(PKG)
    params = LaunchConfiguration("params_file")
    map_dir = LaunchConfiguration("map_dir")
    common = [params, {"use_sim_time": True}]

    def nav_node(package, executable, name, extra=None):
        return Node(package=package, executable=executable, name=name, output="screen", parameters=common + (extra or []))

    bringup = Node(package=PKG, executable="bringup", name="hn_nav2_bringup", output="screen",
                   parameters=[{"use_sim_time": True, "check": LaunchConfiguration("check")}])
    # 목표('2D Goal Pose')의 시각이 Nav2와 같은 시뮬레이션 시간이어야 하므로 use_sim_time을 줍니다.
    rviz = Node(package="rviz2", executable="rviz2", name="rviz2", output="screen",
                arguments=["-d", LaunchConfiguration("rviz_config")], parameters=[{"use_sim_time": True}],
                condition=IfCondition(LaunchConfiguration("rviz")))
    return LaunchDescription([
        DeclareLaunchArgument("map", default_value="latest", description="지도 버전(sim_scenes/maps.json의 이름 또는 latest)"),
        DeclareLaunchArgument("maps_file", default_value=DEFAULT_MAPS_FILE, description="지도 목록(sim_scenes/maps.json)"),
        DeclareLaunchArgument("map_dir", default_value="", description="map.yaml과 keepout_mask.yaml이 있는 폴더(비우면 map:=에서 정함)"),
        DeclareLaunchArgument("params_file", default_value=os.path.join(share, "config", "nav2_params.yaml")),
        DeclareLaunchArgument("check", default_value="true", description="기동 뒤 금지 구역 100% 통행 불가 검사"),
        DeclareLaunchArgument("sim_nogo_yaml", default_value="", description="시뮬레이터 이동 금지 층(tools/map/sim_nogo_mask.py, 비우면 map:=에서 정함)"),
        DeclareLaunchArgument("rviz", default_value="true", description="RViz 창을 같이 띄움(시뮬레이션 시간, Fixed Frame pair360_map, 시점은 로봇을 따라감). 창이 없는 곳에서는 false"),
        DeclareLaunchArgument("rviz_config", default_value=os.path.join(share, "config", "sim_nav2.rviz")),
        OpaqueFunction(function=_resolve_and_check),
        rviz,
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
