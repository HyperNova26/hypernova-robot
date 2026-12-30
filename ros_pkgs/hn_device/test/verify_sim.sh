#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build only the pinned ROS interface plus the local M1, M2 and M3 simulation packages.
set -eo pipefail
if [[ $# -gt 1 || ( $# -eq 1 && "$1" != "--physics" ) ]]; then
    echo "Usage: bash test/verify_sim.sh [--physics]" >&2
    exit 2
fi
pkg=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
root=$(git -C "$pkg" rev-parse --show-toplevel)
revision=44c6847207db06d232d8eee19bccab473123f815
git -C "$root" cat-file -e "$revision^{commit}" || {
    echo "기준 커밋이 필요합니다. git fetch origin main으로 받으십시오." >&2
    exit 1
}
base=${ROS_DOMAIN_ID:-70}
if [[ ! $base =~ ^[1-9][0-9]?$ ]] || ((base > 83)); then
    echo "시험용 ROS_DOMAIN_ID 시작값은 1~83 중에 선택하십시오." >&2
    exit 2
fi
work=$(mktemp -d "${TMPDIR:-/tmp}/hn-m3.XXXXXXXX")
echo "M3 build and reports: $work"
paths=(ros_pkgs/hn_interfaces)
if [[ ${1:-} == "--physics" ]]; then
    paths+=(policies/route_walk tools/map/synthetic_hfield_scene.py policies/urdf_v1 description/hn_v1_hyper)
fi
git -C "$root" archive "$revision" "${paths[@]}" | tar -x -C "$work"
cd "$work"
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_LOG_DIR="$work/ros-log"
unset ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
export PYTHONDONTWRITEBYTECODE=1
# The M3 writer checks require a matching discovery and received-message GID.
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
packages=(ros_pkgs/hn_interfaces "$root/ros_pkgs/hn_motion_guard"
          "$root/ros_pkgs/hn_device_protocol" "$root/ros_pkgs/hn_sim_interfaces" "$pkg")
colcon build --base-paths "${packages[@]}" --packages-up-to hn_device
source "$work/install/local_setup.bash"
colcon test --base-paths "${packages[@]}" --packages-select hn_motion_guard hn_device_protocol hn_device \
    --return-code-on-test-failure
colcon test-result --verbose

cases=(ownership permit app nav unauthorized downlink motion_authority hn_device fake_walk writer tx_writer
       drop_part corrupt duplicate reverse silent estop axis_fault clock localization)
if [[ ${1:-} == "--physics" ]]; then
    export MUJOCO_GL=disable OPENBLAS_NUM_THREADS=1
    python3 -B tools/map/synthetic_hfield_scene.py --kind flat --out "$work/flat"
    "${HN_ACTOR_PYTHON:-python3}" -B policies/route_walk/export_actor.py policies/urdf_v1/policy_io.yaml \
        policies/urdf_v1/pretrained/hn_hyperv1_rough_lidar_model_4999.pt "$work/actor.npz"
    python3 -B "$root/ros_pkgs/hn_device_protocol/test/physics_trace.py" --root "$work" --out "$work/trace.txt"
    python3 -B "$pkg/test/audit_trace.py" --profile "$root/policies/hyper/joint_limits_v0.1.json" \
        --trace "$work/trace.txt" --out "$work/limits.json"
    cases+=(physics)
fi
mkdir "$work/reports"
failed=0
for index in "${!cases[@]}"; do
    scenario=${cases[index]}
    export ROS_DOMAIN_ID=$((base + index))
    args=()
    if [[ $scenario == physics ]]; then args=(--trace "$work/trace.txt"); fi
    echo "Scenario $scenario (domain $ROS_DOMAIN_ID)"
    if ! python3 -B "$pkg/test/graph.py" "$scenario" --output "$work/reports/$scenario.json" \
            "${args[@]}" 2>"$work/reports/$scenario.log"; then
        cat "$work/reports/$scenario.log" >&2
        failed=$((failed + 1))
    fi
done
echo "M3 graph: ${#cases[@]} scenarios, $failed failures"
test "$failed" -eq 0
