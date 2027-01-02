#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Independent Jazzy global costmap regression. No robot, controller or motion goals.
set -eo pipefail
if (( $# )) || [[ ! ${ROS_DOMAIN_ID:-12} =~ ^[1-9][0-9]?$ ]]; then
    echo "Usage: ROS_DOMAIN_ID=12 [HN_NAV2_PREFIX=...] bash test/verify_campus.sh" >&2
    exit 2
fi
pkg=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
root=$(cd "$pkg/../.." && pwd)
. "$pkg/sim/sim_paths.sh"
work=$(mktemp -d "${TMPDIR:-/tmp}/hn-campus.XXXXXXXX")
echo "Campus costmap reports: $work"
python3 -B "$root/tools/sim_inputs.py" "$work" ros_pkgs/hn_nav2_sim/config/nav2_params.yaml tools/map/sim_nogo_mask.py
source /opt/ros/jazzy/setup.bash
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-12} ROS_HOME="$work/ros-home" ROS_LOG_DIR="$work/ros-log"
. "$root/tools/fastdds_sim.sh"
hn_patrol_use_nav2_prefix
export PYTHONPATH="$pkg:${PYTHONPATH:-}"
cd "$work"
for trial in positive negative; do
    if ! python3 -Bu "$pkg/sim/campus_nav2.py" "$trial" >"$trial.log" 2>&1; then
        tail -60 "$trial.log" >&2
        exit 1
    fi
    grep '^PASS' "$trial.log"
done
