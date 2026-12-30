#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# M6 rehearsal only. No real device drivers, hardware target, firmware or flashing.
set -eo pipefail
ros=0
physics=0
for option in "$@"; do
    case "$option" in
        --ros) ros=1 ;;
        --physics) physics=1 ;;
        --full) ros=1; physics=1 ;;
        *) echo "Usage: bash tools/m6_sim/verify_sim.sh [--ros] [--physics] [--full]" >&2; exit 2 ;;
    esac
done
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
root=$(git -C "$here" rev-parse --show-toplevel)
work=$(mktemp -d "${TMPDIR:-/tmp}/hn-m6.XXXXXXXX")
echo "M6 simulation build and reports: $work"
cd "$work"
revision=44c6847207db06d232d8eee19bccab473123f815
unset M6_SIM_ROOT HN_M6_INTERFACES_PREFIX
args=()
paths=()
if ((ros)); then
    paths+=(ros_pkgs/hn_interfaces)
    args+=(--ros)
fi
if ((physics)); then
    paths+=(policies/route_walk policies/urdf_v1 description/hn_v1_hyper tools/map/synthetic_hfield_scene.py)
    args+=(--physics-root "$work")
fi
if ((${#paths[@]})); then
    git -C "$root" archive "$revision" "${paths[@]}" | tar -x -C "$work"
fi
if ((ros)); then
    source /opt/ros/jazzy/setup.bash
    export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_LOG_DIR="$work/ros-log"
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-96}" RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER
    if [[ ! $ROS_DOMAIN_ID =~ ^[1-9][0-9]?$ ]]; then
        echo "Use a dedicated ROS_DOMAIN_ID from 1 to 99." >&2
        exit 2
    fi
    export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
    packages=(ros_pkgs/hn_interfaces "$root/ros_pkgs/hn_sim_interfaces" "$root/ros_pkgs/hn_device_protocol"
              "$root/ros_pkgs/hn_motion_guard" "$root/ros_pkgs/hn_device")
    colcon build --base-paths "${packages[@]}" --packages-up-to hn_device
    source "$work/install/local_setup.bash"
    export HN_M6_INTERFACES_PREFIX="$work/install/hn_interfaces"
fi
export PYTHONPATH="$root/tools:$root/ros_pkgs/hn_patrol:${PYTHONPATH:-}"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
if ((physics)); then
    export MUJOCO_GL=disable
    python3 -B tools/map/synthetic_hfield_scene.py --kind flat --out "$work/flat"
    "${HN_ACTOR_PYTHON:-python3}" -B policies/route_walk/export_actor.py policies/urdf_v1/policy_io.yaml \
        policies/urdf_v1/pretrained/hn_hyperv1_rough_lidar_model_4999.pt "$work/actor.npz"
    export M6_SIM_ROOT="$work"
fi
python3 -B -m pytest -p no:cacheprovider -q "$here"
python3 -B -m m6_sim --output "$work/rehearsal.json" "${args[@]}"
