#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Nav2 연결(G-009)용 시뮬레이터 실행. run_route.sh를 NAV=1과 기본 박스 장애물로 부릅니다.
# 그다음 다른 터미널에서 Nav2와 RViz를 띄웁니다: ./docker/hn sim ros2 launch hn_nav2_sim sim_nav2.launch.py
#
# 사용법 (저장소 최상위에서)
#   ./tools/demo/run_route_nav2.sh isaaclab                    # Isaac Lab 창. S-009 데모 출발점(-48.46, 119.61), 박스 1개
#   ./tools/demo/run_route_nav2.sh mujoco                      # MuJoCo 창
#   ./tools/demo/run_route_nav2.sh isaacsim                    # Isaac Sim 창(점군 없음, cmd_vel·odom·TF만)
#   BOXES=none ./tools/demo/run_route_nav2.sh isaaclab         # 박스 없이
#   BOXES="x,y,sx,sy,sz[,yaw_deg];..." ./tools/demo/run_route_nav2.sh isaaclab   # 다른 박스(지도 좌표 m, 크기 m)
#   HEADLESS=1 UNTIL=300 ./tools/demo/run_route_nav2.sh mujoco # 창 없이(실시간), 시뮬레이션 300 s에 끝냄
# 그 밖의 환경 변수(NAV_START, NAV_LIDAR, NAV_STAND, ROS_DOMAIN 등)는 run_route.sh 머리말을 봅니다.
set -euo pipefail
[ $# -eq 0 ] && { sed -n '3,13p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; exit 0; }

# 기본 박스: S-009 출발점에서 동쪽(+x)으로 6 m, 첫 구간 경로 위. 0.6 x 0.6 x 0.8 m(2026-11-30 Isaac Lab 132 m 시험과 같은 위치)
DEFAULT_BOXES="-42.5,119.6,0.6,0.6,0.8"
BOXES="${BOXES:-$DEFAULT_BOXES}"
[ "$BOXES" = none ] && BOXES=""

NAV=1 BOXES="$BOXES" exec "$(dirname "${BASH_SOURCE[0]}")/run_route.sh" "$@"
