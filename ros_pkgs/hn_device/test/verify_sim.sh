#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# M3 and receive-only M4 use the same pinned ROS interface and offline physics inputs.
set -eo pipefail
stage=M3
base=${ROS_DOMAIN_ID:-70}
if [[ ${1:-} == "--bench" ]]; then
    stage=M4
    base=${ROS_DOMAIN_ID:-51}
    shift
elif [[ ${1:-} == "--policy" && $# == 1 ]]; then
    stage=M21
    base=${ROS_DOMAIN_ID:-40}
    shift
fi
if [[ $# -gt 1 || ( $# -eq 1 && "$1" != "--physics" ) ]]; then
    echo "Usage: bash test/verify_sim.sh [--bench] [--physics] | --policy" >&2
    exit 2
fi
pkg=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
root=$(git -C "$pkg" rev-parse --show-toplevel)
revision=44c6847207db06d232d8eee19bccab473123f815
git -C "$root" cat-file -e "$revision^{commit}" || {
    echo "기준 커밋이 필요합니다. git fetch origin main으로 받으십시오." >&2
    exit 1
}
if [[ ! $base =~ ^[1-9][0-9]?$ ]] || ((base > 83)); then
    echo "시험용 ROS_DOMAIN_ID 시작값은 1~83 중에 선택하십시오." >&2
    exit 2
fi
work=$(mktemp -d "${TMPDIR:-/tmp}/hn-${stage,,}.XXXXXXXX")
echo "$stage build and reports: $work"
paths=(ros_pkgs/hn_interfaces)
if [[ ${1:-} == "--physics" || $stage == M21 ]]; then
    paths+=(policies/route_walk tools/map/synthetic_hfield_scene.py policies/urdf_v1 description/hn_v1_hyper)
fi
if [[ $stage == M21 ]]; then
    paths+=(policies/urdf_v0 description/hn_v0_go2/hypernova_go2.urdf)
fi
git -C "$root" archive "$revision" "${paths[@]}" | tar -x -C "$work"
cd "$work"
source /opt/ros/jazzy/setup.bash
export ROS_LOG_DIR="$work/ros-log" ROS_HOME="$work/ros-home"
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
export PYTHONDONTWRITEBYTECODE=1
packages=(ros_pkgs/hn_interfaces "$root/ros_pkgs/hn_motion_guard"
          "$root/ros_pkgs/hn_device_protocol" "$root/ros_pkgs/hn_sim_interfaces" "$pkg")
colcon build --base-paths "${packages[@]}" --packages-up-to hn_device
source "$work/install/local_setup.bash"
# Writer checks require a matching discovery and received-message GID.
. "$root/tools/fastdds_sim.sh"
tests=(hn_device_protocol hn_device)
if [[ $stage != M4 ]]; then tests+=(hn_motion_guard); fi
colcon test --base-paths "${packages[@]}" --packages-select "${tests[@]}" \
    --return-code-on-test-failure
colcon test-result --verbose

if [[ ${1:-} == "--physics" || $stage == M21 ]]; then
    export MUJOCO_GL=disable OPENBLAS_NUM_THREADS=1
    python3 -B tools/map/synthetic_hfield_scene.py --kind flat --out "$work/flat"
    if [[ $stage == M21 ]]; then
        export HN_M21_ASSETS="$work" PYTHONPATH="$root/policies:$root/tools:${PYTHONPATH:-}"
        for model in urdf_v0/pretrained/hn_go2v0_rough_model_3849 urdf_v1/pretrained/hn_hyperv1_rough_lidar_model_4999; do
            "${HN_ACTOR_PYTHON:-python3}" -B policies/route_walk/export_actor.py \
                "policies/${model%%/*}/policy_io.yaml" "policies/$model.pt" "actor-${model##*_}.npz"
        done
        python3 -B -m pytest -q -p no:cacheprovider "$root/policies/hn_policy/test"
        python3 -B "$pkg/test/policy_physics.py" --root "$work" --output "$work/physics.json"
        cases=(switch missing nan limit delay error killed recorded)
        failed=0
        for i in "${!cases[@]}"; do
            export ROS_DOMAIN_ID=$((base + i))
            out="$work/reports/${cases[i]}"
            mkdir -p "$out"
            echo "M21 ${cases[i]} (domain $ROS_DOMAIN_ID)"
            if ! python3 -B "$pkg/test/policy_graph.py" "${cases[i]}" --output "$out" >"$out/log" 2>&1; then
                cat "$out/log" >&2
                failed=$((failed + 1))
            fi
        done
        echo "M21 graph: ${#cases[@]} scenarios, $failed failures"
        test "$failed" -eq 0
        exit
    fi
    "${HN_ACTOR_PYTHON:-python3}" -B policies/route_walk/export_actor.py policies/urdf_v1/policy_io.yaml \
        policies/urdf_v1/pretrained/hn_hyperv1_rough_lidar_model_4999.pt "$work/actor.npz"
    python3 -B "$root/ros_pkgs/hn_device_protocol/test/physics_trace.py" --root "$work" --out "$work/trace.txt"
fi
mkdir "$work/reports"
failed=0
if [[ $stage == M4 ]]; then
    index=0
    modes=(faults)
    if [[ ${1:-} == "--physics" ]]; then modes+=(physics); fi
    for mode in "${modes[@]}"; do
        args=()
        if [[ $mode == physics ]]; then args=(--trace "$work/trace.txt"); fi
        for board in PCBA R7; do
            for leg in FL FR RL RR; do
                export ROS_DOMAIN_ID=$((base + index))
                report="$work/reports/${mode}_${board}_${leg}"
                echo "BENCH $mode $board $leg (domain $ROS_DOMAIN_ID)"
                if ! python3 -B "$pkg/test/bench_graph.py" --board "$board" --leg "$leg" \
                        --output "$report.json" "${args[@]}" >"$report.log" 2>&1; then
                    cat "$report.log" >&2
                    failed=$((failed + 1))
                else
                    tail -1 "$report.log"
                fi
                index=$((index + 1))
            done
        done
    done
    echo "M4 graph: $index scenarios, $failed failures"
    test "$failed" -eq 0
    exit
fi

cases=(ownership permit app nav unauthorized downlink motion_authority hn_device fake_walk writer tx_writer
       drop_part corrupt duplicate reverse silent estop axis_fault clock localization
       pending_app invalid_feedback localization_jump)
if [[ ${1:-} == "--physics" ]]; then
    python3 -B "$pkg/test/audit_trace.py" --profile "$root/policies/hyper/joint_limits_v0.1.json" \
        --trace "$work/trace.txt" --out "$work/limits.json"
    cases+=(physics)
fi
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
