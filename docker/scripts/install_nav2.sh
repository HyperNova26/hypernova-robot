#!/usr/bin/env bash
# Nav2(ROS 2 Navigation). ros, sim 두 target이 같은 스크립트를 씁니다(docker/Dockerfile).
#
#   - navigation2: map_server, planner·controller·behavior 서버, bt_navigator, costmap 필터(KeepoutFilter) 등
#   - nav2-bringup: 기본 launch와 설정 예
#
# 공용 ROS 레이어(install_ros_deps.sh)가 만든 날짜 고정 snapshot apt 저장소에서 받습니다. 그 레이어 뒤에 따로 두어서,
# 이 목록을 바꿔도 앞 레이어(ROS 기본, robot venv, LIO)를 다시 빌드하지 않습니다.
# 필요한 환경변수(docker/.env): ROS_DISTRO       root로 실행합니다.
set -euo pipefail

: "${ROS_DISTRO:?ROS_DISTRO가 비어 있습니다. docker/.env 값을 build arg로 넘겨야 합니다 (./docker/hn build ...)}"
export DEBIAN_FRONTEND=noninteractive

apt-get update
apt-get install -y --no-install-recommends \
  "ros-${ROS_DISTRO}-navigation2" \
  "ros-${ROS_DISTRO}-nav2-bringup"
apt-get clean
rm -rf /var/lib/apt/lists/*
