# SPDX-License-Identifier: Apache-2.0
# Copyright 2026 HYPERNOVA contributors
"""Super-LIO와 hn_lio_bridge를 같이 띄워 Nav2 계약(pair360_map → odom → trunk, /odom)을 냅니다.

  ros2 launch hn_lio_bridge super_lio_nav2.launch.py lio_params:=<super_lio yaml> \
      [registration_env:=<..._superlio.env>] [urdf:=<description/hn_v1_hyper/hypernova_hyper.urdf>] \
      [use_sim_time:=true] [start_lio:=false]

- Super-LIO의 TF(world → imu)는 /lio/tf로 옮깁니다. 그대로 두면 Super-LIO가 고정 이름 imu를 world 아래에 붙여
  Nav2 TF 나무(pair360_map → odom → trunk → ...)와 따로 노는 두 번째 나무가 생기고, imu를 trunk 아래에도 두면 부모가 둘이 됩니다.
  Super-LIO(f89f48d)에는 TF를 끄는 파라미터가 없습니다.
- lio_params는 Super-LIO와 브리지에 같이 줍니다. 브리지는 그중 lio.extrinsic.lidar_imu만 읽습니다(같은 값을 두 곳에 적지 않으려고).
- urdf를 주면 robot_state_publisher로 trunk → front_lidar(고정 관절)를 내고, front_lidar → mlx_lidar 항등 별칭을 붙입니다
  (시뮬레이터도 front_lidar 장착 위치를 mlx_lidar로 냅니다). 로봇 형상은 description/에서만 읽습니다.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

PKG = "hn_lio_bridge"
LIO_TF_TOPIC = "/lio/tf"


def _robot_description(context):
    urdf = LaunchConfiguration("urdf").perform(context)
    if not urdf:
        return []
    sim = LaunchConfiguration("use_sim_time").perform(context).lower() in ("true", "1")
    with open(urdf, encoding="utf-8") as f:
        description = f.read()
    lidar = LaunchConfiguration("lidar_frame").perform(context)
    urdf_lidar = LaunchConfiguration("urdf_lidar_frame").perform(context)
    nodes = [Node(package="robot_state_publisher", executable="robot_state_publisher", name="robot_state_publisher",
                  output="screen", parameters=[{"robot_description": description, "use_sim_time": sim}])]
    if urdf_lidar and urdf_lidar != lidar:
        nodes.append(Node(package="tf2_ros", executable="static_transform_publisher", name="lidar_frame_alias",
                          output="screen", arguments=["--frame-id", urdf_lidar, "--child-frame-id", lidar],
                          parameters=[{"use_sim_time": sim}]))
    return nodes


def _bridge(context):
    sim = LaunchConfiguration("use_sim_time").perform(context).lower() in ("true", "1")
    overrides = {"use_sim_time": sim, "lidar_frame": LaunchConfiguration("lidar_frame").perform(context)}
    reg = LaunchConfiguration("registration_env").perform(context)
    if reg:
        overrides["registration_env"] = reg
    lio_params = LaunchConfiguration("lio_params").perform(context)
    lio = Node(package="super_lio", executable="super_lio_node", name="super_lio", output="screen",
               parameters=[lio_params, {"use_sim_time": sim}],
               remappings=[("/tf", LIO_TF_TOPIC)],
               condition=IfCondition(LaunchConfiguration("start_lio")))
    bridge = Node(package=PKG, executable="lio_bridge", name="hn_lio_bridge", output="screen",
                  parameters=[lio_params, LaunchConfiguration("bridge_params").perform(context), overrides])
    return [lio, bridge]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("lio_params", description="Super-LIO 설정 파일(예: replay/super_lio_mlx.yaml). 브리지도 lio.extrinsic.lidar_imu를 여기서 읽음"),
        DeclareLaunchArgument("bridge_params", default_value=PathJoinSubstitution([FindPackageShare(PKG), "config", "lio_bridge.yaml"])),
        DeclareLaunchArgument("registration_env", default_value="", description="pair360_map ← odom(= Super-LIO world) 초기 정합, START_X..START_YAW(m, rad)"),
        DeclareLaunchArgument("use_sim_time", default_value="false", description="bag 재생이면 true(ros2 bag play --clock)"),
        DeclareLaunchArgument("start_lio", default_value="true", description="false면 브리지만(Super-LIO는 따로 띄움. 그때도 -r /tf:=/lio/tf 필요)"),
        DeclareLaunchArgument("urdf", default_value="", description="주면 robot_state_publisher로 trunk → LiDAR 장착 TF를 냄"),
        DeclareLaunchArgument("urdf_lidar_frame", default_value="front_lidar", description="URDF의 LiDAR link 이름"),
        DeclareLaunchArgument("lidar_frame", default_value="mlx_lidar", description="Nav2·대시보드가 쓰는 LiDAR frame"),
        OpaqueFunction(function=_robot_description),
        OpaqueFunction(function=_bridge),
    ])
