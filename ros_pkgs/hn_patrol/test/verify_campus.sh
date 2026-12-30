#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Independent Jazzy global costmap regression. No robot, controller or motion goals.
set -eo pipefail
if (( $# )) || [[ ! ${ROS_DOMAIN_ID:-12} =~ ^[1-9][0-9]?$ ]]; then
    echo "Usage: ROS_DOMAIN_ID=12 [HN_NAV2_PREFIX=...] bash test/verify_campus.sh" >&2
    exit 2
fi
pkg=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
root=$(git -C "$pkg" rev-parse --show-toplevel)
work=$(mktemp -d "${TMPDIR:-/tmp}/hn-campus.XXXXXXXX")
echo "Campus costmap reports: $work"
revision=44c6847207db06d232d8eee19bccab473123f815
git -C "$root" archive "$revision" ros_pkgs/hn_nav2_sim/config/nav2_params.yaml \
    tools/map/sim_nogo_mask.py | tar -x -C "$work"
source /opt/ros/jazzy/setup.bash
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-12} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_HOME="$work/ros-home" ROS_LOG_DIR="$work/ros-log"
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
if [[ -n ${HN_NAV2_PREFIX:-} ]]; then
    prefix=$(cd "$HN_NAV2_PREFIX" && pwd)
    export AMENT_PREFIX_PATH="$prefix:$AMENT_PREFIX_PATH"
    export LD_LIBRARY_PATH="$prefix/lib:$prefix/../../../usr/lib:${LD_LIBRARY_PATH:-}"
    export PYTHONPATH="$prefix/lib/python3.12/site-packages:$prefix/local/lib/python3.12/dist-packages:${PYTHONPATH:-}"
fi
export PYTHONPATH="$pkg:${PYTHONPATH:-}"
cd "$work"
for trial in positive negative; do
    if ! python3 -Bu "$pkg/test/campus_nav2.py" "$trial" >"$trial.log" 2>&1; then
        tail -60 "$trial.log" >&2
        exit 1
    fi
    grep '^PASS' "$trial.log"
done
