#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Standalone MOCK regressions, an isolated localhost Nav2 graph, optional offline physics.
set -eo pipefail
case "${1:-}" in
  --mock|--physics|"") ;;
  *) echo "Usage: bash test/verify_sim.sh [--mock|--physics]" >&2; exit 2 ;;
esac
test $# -le 1 || exit 2
pkg=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
root=$(git -C "$pkg" rev-parse --show-toplevel)
export PYTHONDONTWRITEBYTECODE=1
gateway="$root/ros_pkgs/hn_gateway"
export PYTHONPATH="$pkg:$gateway:${PYTHONPATH:-}"
python3 -B -m pytest -p no:cacheprovider -q "$pkg/test" "$gateway/test"
if [[ ${1:-} == --mock ]]; then exit 0; fi

base=${ROS_DOMAIN_ID:-91}
if [[ ! $base =~ ^[1-9][0-9]?$ ]] || ((base > 96)); then
    echo "Choose a dedicated ROS_DOMAIN_ID from 1 to 96. Four consecutive domains are used." >&2
    exit 2
fi
work=$(mktemp -d "${TMPDIR:-/tmp}/hn-m5.XXXXXXXX")
echo "M5 build and reports: $work"
revision=44c6847207db06d232d8eee19bccab473123f815
nav=ros_pkgs/hn_nav2_sim/config/nav2_params.yaml
paths=(ros_pkgs/hn_interfaces ros_pkgs/hn_robot_state policies/route_walk "$nav")
if [[ ${1:-} == --physics ]]; then
    paths+=(policies/urdf_v1 tools/map/synthetic_hfield_scene.py description/hn_v1_hyper)
fi
git -C "$root" archive "$revision" "${paths[@]}" | tar -x -C "$work"
cd "$work"
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_LOG_DIR="$work/ros-log"
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
packages=(ros_pkgs/hn_interfaces "$root/ros_pkgs/hn_sim_interfaces" "$root/ros_pkgs/hn_motion_guard" "$pkg" "$gateway")
PYTHONDONTWRITEBYTECODE= colcon build --base-paths "${packages[@]}" --packages-up-to hn_patrol hn_gateway --cmake-args --no-warn-unused-cli -DHN_BUILD_M5=ON
source "$work/install/local_setup.bash"
export PYTHONPATH="$work/policies/route_walk:$work/ros_pkgs/hn_robot_state:$PYTHONPATH"
# A separate Jazzy prefix is useful on a host with only the base ROS installation.
if [[ -n ${HN_NAV2_PREFIX:-} ]]; then
    export AMENT_PREFIX_PATH="$HN_NAV2_PREFIX:$AMENT_PREFIX_PATH"
    export LD_LIBRARY_PATH="$HN_NAV2_PREFIX/lib:$LD_LIBRARY_PATH"
    export PYTHONPATH="$HN_NAV2_PREFIX/lib/python3.12/site-packages:$PYTHONPATH"
fi
for case_name in patrol tilt collapse guard_exit; do
    export ROS_DOMAIN_ID=$base
    base=$((base+1))
    args=()
    if [[ $case_name != patrol ]]; then args=(--fault-only "$case_name"); fi
    log="$work/$case_name.log"
    if ! python3 -B "$pkg/test/ros_patrol.py" --nav2 "$work/$nav" --output "$work/$case_name.json" \
        "${args[@]}" >"$log" 2>&1; then
        tail -60 "$log" >&2
        exit 1
    fi
    grep '^PASS' "$log"
done
if [[ ${1:-} == --physics ]]; then
    export MUJOCO_GL=disable OPENBLAS_NUM_THREADS=1
    python3 -B tools/map/synthetic_hfield_scene.py --kind flat --out "$work/flat"
    "${HN_ACTOR_PYTHON:-python3}" -B policies/route_walk/export_actor.py policies/urdf_v1/policy_io.yaml \
        policies/urdf_v1/pretrained/hn_hyperv1_rough_lidar_model_4999.pt "$work/actor.npz"
    python3 -B "$pkg/test/physics_replay.py" --root "$work" --input "$work/patrol.json" --output "$work/physics.json"
fi
