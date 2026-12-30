#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build against the agreed interface revision without changing the active checkout.
set -eo pipefail
if [[ $# -gt 1 || ( $# -eq 1 && "$1" != "--physics" ) ]]; then
    echo "Usage: bash test/verify_sim.sh [--physics]" >&2
    exit 2
fi

pkg=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
root=$(git -C "$pkg" rev-parse --show-toplevel)
revision=44c6847207db06d232d8eee19bccab473123f815
git -C "$root" cat-file -e "$revision^{commit}" || {
    echo "기준 커밋이 필요합니다. 저장소에서 git fetch origin main을 실행하십시오." >&2
    exit 1
}
work=$(mktemp -d "${TMPDIR:-/tmp}/hn-guard.XXXXXXXX")
echo "M1 build and logs: $work"
paths=(ros_pkgs/hn_interfaces ros_pkgs/hn_robot_state policies/route_walk)
if [[ ${1:-} == "--physics" ]]; then
    paths+=(tools/map/synthetic_hfield_scene.py policies/urdf_v1 description/hn_v1_hyper)
fi
git -C "$root" archive "$revision" "${paths[@]}" | tar -x -C "$work"
cd "$work"

source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_LOG_DIR="$work/ros-log"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-87}"
unset ROS_STATIC_PEERS
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
colcon build --base-paths ros_pkgs/hn_interfaces "$pkg" --packages-up-to hn_motion_guard
source "$work/install/local_setup.bash"
export PYTHONPATH="$work/policies/route_walk:$work/ros_pkgs/hn_robot_state:$PYTHONPATH"
colcon test --base-paths "$pkg" --packages-select hn_motion_guard --return-code-on-test-failure
colcon test-result --verbose
python3 -B "$pkg/test/run_sim_nav.py"

if [[ ${1:-} == "--physics" ]]; then
    export MUJOCO_GL=disable OPENBLAS_NUM_THREADS=1
    python3 -B tools/map/synthetic_hfield_scene.py --kind flat --out "$work/flat"
    "${HN_ACTOR_PYTHON:-python3}" -B policies/route_walk/export_actor.py policies/urdf_v1/policy_io.yaml \
        policies/urdf_v1/pretrained/hn_hyperv1_rough_lidar_model_4999.pt "$work/actor.npz"
    for scenario in baseline stale collapse; do
        python3 -B "$pkg/test/run_mujoco.py" --root "$work" --actor "$work/actor.npz" \
            --scene "$work/flat/scene/scene.xml" --scenario "$scenario" --log "$work/$scenario.jsonl"
    done
fi
