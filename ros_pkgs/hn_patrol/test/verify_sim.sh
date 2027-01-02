#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# MOCK regression, isolated localhost Nav2, offline physics or a live SIM web console.
set -eo pipefail
usage() {
    echo "       For --m36, --m42, --m48 or --route12, prefix with [--board R7|L3_SIM] [--policy CampusTrot|OmniTrot|HYPER4999]" >&2
    echo "Usage: bash test/verify_sim.sh [--mock|--physics|--web|--gait|--gait-stress [localization|crossing|library]|--serve [--port PORT]|--campus [--serve [--port PORT]]]" >&2
    echo "       bash test/verify_sim.sh --gait-repeat [compound|patrol [2-9]|library [2-9]]" >&2
    echo "       bash test/verify_sim.sh --gait-robust [baseline|friction|payload|gyro13|gyro37|delay20|delay120|combined13|combined37|library]" >&2
    echo "       bash test/verify_sim.sh --gait-timing [delay20|delay120|combined13|library]" >&2
    echo "       bash test/verify_sim.sh --gait-settle [library|combined13|delay20|delay120 [5|10|25 [1-9]]]" >&2
    echo "       bash test/verify_sim.sh --gait-turn [library|combined13|delay20|delay120 [1-9]]" >&2
    echo "       bash test/verify_sim.sh --gait-refine [library|combined13|delay20|delay120 [1-9]]" >&2
    echo "       bash test/verify_sim.sh --gait-fastdds [delay20|combined13|delay120|library [1-4]]" >&2
    echo "       bash test/verify_sim.sh --gait-fresh [combined13|delay20|delay120|library|gap|edge [1-4]]" >&2
    echo "       bash test/verify_sim.sh --gait-queue [complete|stall [1-4]]" >&2
    echo "       bash test/verify_sim.sh --m24 [complete|stall|handoff|--serve [--port PORT]]" >&2
    echo "       bash test/verify_sim.sh --m25 [patrol|crossing|localization|scan|frame|--serve [--port PORT]]" >&2
    echo "       bash test/verify_sim.sh --m26 [patrol|crossing|scan|crc|soak|--serve [--port PORT]]" >&2
    echo "       bash test/verify_sim.sh --m32 [complete|stall|mid|blocked|crossing|handoff|crc|--serve [--port PORT]]" >&2
    echo "       bash test/verify_sim.sh --m33 [pilot|freeze|disconnect|corridor] [--serve [--port PORT]]" >&2
    echo "       bash test/verify_sim.sh --m27 [--driver PORT | --replay EVIDENCE M26_WORK SANITIZED_BRIDGE]" >&2
    echo "       bash test/verify_sim.sh --m34 [complete|early|frame|scan|disconnect|crc]" >&2
    echo "       bash test/verify_sim.sh --m35 [handoff|complete|crc]" >&2
    echo "       bash test/verify_sim.sh --m36 [patrol|blocked|stall|missing|return|--serve [--port PORT]]" >&2
    echo "       bash test/verify_sim.sh --m38|--m39|--m40|--m41" >&2
    echo "       bash test/verify_sim.sh --route12 [--remote|--serve [--port PORT]]" >&2
    echo "       bash test/verify_sim.sh --m48|--timing-probe|--final-veto-probe [deadline|revoked]" >&2
    echo "       bash test/verify_sim.sh --m42 [recover|mismatch|--serve [--port PORT]]" >&2
    echo "       bash test/verify_sim.sh --m27-1" >&2
    exit 2
}
milestone=m5
contracts=0
stability=0
acceptance=0
recovery=0
remote=0
route12=0
route_args=()
board=R7
policy=CampusTrot
bridge_name=loop_bridge
if [[ ${1:-} == --board || ${1:-} == --policy ]]; then
    if [[ $1 == --board ]]; then
        [[ ${2:-} =~ ^(R7|L3_SIM)$ ]] || usage
        board=$2
        if [[ $board == L3_SIM ]]; then bridge_name=loop_bridge_l3; fi
        shift 2
    fi
    if [[ ${1:-} == --policy ]]; then
        [[ ${2:-} =~ ^(CampusTrot|OmniTrot|HYPER4999)$ ]] || usage
        policy=$2
        shift 2
    fi
    [[ ${1:-} =~ ^--(m36|m42|m48|route12|final-veto-probe)$ ]] || usage
fi
if [[ ${1:-} == --m48 ]]; then
    [[ $# == 1 ]] || usage
    remote=1
    set -- --m42
elif [[ ${1:-} == --final-veto-probe ]]; then
    [[ $# == 2 && $2 =~ ^(deadline|revoked)$ ]] || usage
    route12=1
    route_args=("$@")
    set -- --m36 patrol
elif [[ ${1:-} == --route12 ]]; then
    shift
    route12=1
    if [[ ${1:-} == --serve ]]; then
        set -- --m36 "$@"
    else
        [[ $# == 0 || ( $# == 1 && $1 == --remote ) ]] || usage
        route_args=("$@")
        set -- --m36 patrol
    fi
elif [[ ${1:-} == --timing-probe ]]; then
    [[ $# == 1 ]] || usage
    route12=1
    route_args=(--timing-probe)
    set -- --m36 patrol
fi
if [[ ${1:-} == --m42 ]]; then
    shift
    contracts=1
    recovery=1
    milestone=m36
    trials=(recover mismatch patrol)
    if [[ ${1:-} != --serve && $# != 0 ]]; then
        [[ $# == 1 && $1 =~ ^(recover|mismatch)$ ]] || usage
        trials=("$1")
        shift
    fi
elif [[ ${1:-} == --m40 || ${1:-} == --m41 ]]; then
    (( $# == 1 )) || usage
    contracts=1
    stability=1
    if [[ $1 == --m41 ]]; then acceptance=1; fi
    set -- --m36 patrol
elif [[ ${1:-} == --m38 || ${1:-} == --m39 ]]; then
    (( $# == 1 )) || usage
    contracts=1
    set -- --m36 patrol
fi
if [[ ${1:-} == --m27 ]]; then
    shift
    exec bash "$(dirname "$0")/../../../tools/m27_sim/verify_sim.sh" "$@"
fi
fault_support=0
if [[ ${1:-} == --m27-1 || ${1:-} == --m27.1 ]]; then
    (( $# == 1 )) || usage
    shift
    milestone=m26
    fault_support=1
    trials=(patrol crossing scan crc crc_support)
elif [[ ${1:-} == --m36 ]]; then
    shift
    milestone=m36
    trials=(patrol blocked stall missing return)
    if [[ ${1:-} != --serve && $# != 0 ]]; then
        [[ $# == 1 && $1 =~ ^(patrol|blocked|stall|missing|return)$ ]] || usage
        trials=("$1")
        shift
    fi
    if (( stability )); then trials=(patrol patrol patrol); fi
    if (( acceptance )); then trials+=(blocked stall missing return); fi
elif [[ ${1:-} == --m35 ]]; then
    shift
    milestone=m35
    trials=(handoff complete crc)
    if (( $# )); then
        [[ $# == 1 && $1 =~ ^(handoff|complete|crc)$ ]] || usage
        trials=("$1")
        shift
    fi
elif [[ ${1:-} == --m34 ]]; then
    shift
    milestone=m34
    trials=(complete early frame scan disconnect crc)
    if (( $# )); then
        [[ $# == 1 && $1 =~ ^(complete|early|frame|scan|disconnect|crc)$ ]] || usage
        trials=("$1")
        shift
    fi
elif [[ ${1:-} == --m33 ]]; then
    shift
    milestone=m33
    trials=(pilot freeze disconnect corridor)
    if [[ ${1:-} != --serve && $# != 0 ]]; then
        [[ $1 =~ ^(pilot|freeze|disconnect|corridor)$ ]] || usage
        trials=("$1")
        shift
        [[ $# == 0 || ( ${1:-} == --serve && ${trials[0]} =~ ^(pilot|corridor)$ ) ]] || usage
    fi
elif [[ ${1:-} == --m32 ]]; then
    shift
    milestone=m32
    trials=(complete stall mid blocked crossing handoff crc)
    if [[ ${1:-} != --serve && $# != 0 ]]; then
        [[ $# == 1 && $1 =~ ^(complete|stall|mid|blocked|crossing|handoff|crc)$ ]] || usage
        trials=("$1")
        set --
    fi
elif [[ ${1:-} == --m26 ]]; then
    shift
    milestone=m26
    trials=(patrol crossing scan crc)
    if [[ ${1:-} != --serve && $# != 0 ]]; then
        [[ $# == 1 && $1 =~ ^(patrol|crossing|scan|crc|soak)$ ]] || usage
        trials=("$1")
        set --
    fi
elif [[ ${1:-} == --m25 ]]; then
    shift
    milestone=m25
    trials=(patrol crossing localization scan frame)
    if [[ ${1:-} != --serve && $# != 0 ]]; then
        [[ $# == 1 && $1 =~ ^(patrol|crossing|localization|scan|frame)$ ]] || usage
        trials=("$1")
        set --
    fi
fi
if [[ ${1:-} == --m24 ]]; then
    shift
    milestone=m24
    m24_case=${1:-complete}
    if [[ $m24_case != --serve ]]; then
        [[ $# -le 1 && $m24_case =~ ^(complete|stall|handoff)$ ]] || usage
        set --
    fi
fi
if [[ ${1:-} == --campus ]]; then
    shift
    milestone=m9
    [[ $# == 0 || $1 == --serve ]] || usage
fi
case "${1:-}" in
  --mock|--physics|"") (( $# <= 1 )) || usage ;;
  --web) (( $# == 1 )) || usage; milestone=m8 ;;
  --gait) (( $# == 1 )) || usage; milestone=m10; trials=(strict patrol stale) ;;
  --gait-queue)
    milestone=m20
    trials=(complete stall)
    repeats=${3-1}
    wait_ticks=5
    [[ $# -le 3 && $repeats =~ ^[1-4]$ ]] || usage
    if (( $# > 1 )); then
        [[ $2 == complete || $2 == stall ]] || usage
        trials=("$2")
    fi ;;
  --gait-fastdds|--gait-fresh)
    if [[ $1 == --gait-fresh ]]; then
        milestone=m19
        audit=freshness
        trials=("${2-combined13}")
    else
        milestone=m18
        audit=fastdds
        trials=("${2-delay20}")
    fi
    pairs=${3-2}
    [[ $# -le 3 && $pairs =~ ^[1-4]$ ]] || usage
    [[ ${trials[0]} =~ ^(delay20|combined13|delay120|library)$ || ($milestone == m19 && ${trials[0]} =~ ^(gap|edge)$) ]] || usage
    wait_ticks=5
    repeats=$((2*pairs)) ;;
  --gait-settle|--gait-turn|--gait-refine)
    trials=("${2-library}")
    if [[ $1 != --gait-settle ]]; then
        audit=${1#--gait-}
        if [[ $audit == refine ]]; then milestone=m17; else milestone=m16; fi
        (( $# <= 3 )) || usage
        wait_ticks=5
        repeats=${3-2}
    else
        milestone=m15
        wait_ticks=${3-5}
        repeats=${4-2}
        [[ $# -le 4 && $wait_ticks =~ ^(5|10|25)$ ]] || usage
    fi
    [[ ${trials[0]} =~ ^(library|combined13|delay20|delay120)$ && $repeats =~ ^[1-9]$ ]] || usage ;;
  --gait-timing)
    milestone=m14
    trials=(delay20 delay120 combined13)
    if (( $# > 1 )); then
        [[ $# == 2 && $2 =~ ^(delay20|delay120|combined13|library)$ ]] || usage
        trials=("$2")
    fi ;;
  --gait-robust)
    milestone=m13
    trials=(baseline friction payload gyro13 gyro37 delay20 delay120 combined13 combined37)
    if (( $# > 1 )); then
        [[ $# == 2 && $2 =~ ^(baseline|friction|payload|gyro13|gyro37|delay20|delay120|combined13|combined37|library)$ ]] || usage
        trials=("$2")
    fi ;;
  --gait-repeat)
    milestone=m12
    trials=(compound patrol library)
    if (( $# > 1 )); then
        [[ $2 =~ ^(compound|patrol|library)$ ]] || usage
        trials=("$2")
    fi
    if (( $# > 2 )); then
        [[ $# == 3 && $2 != compound && $3 =~ ^[2-9]$ ]] || usage
    fi ;;
  --gait-stress)
    milestone=m11
    trials=(localization crossing library)
    if (( $# > 1 )); then
        [[ $# == 2 && $2 =~ ^(localization|crossing|library)$ ]] || usage
        trials=("$2")
    fi ;;
  --serve)
    [[ $# == 1 || ( $# == 3 && $2 == --port && $3 =~ ^[0-9]{1,5}$ && 10#$3 -le 65535 ) ]] || usage
    if [[ $milestone != m9 && $milestone != m24 && $milestone != m25 && $milestone != m26 && $milestone != m3[2346] ]]; then milestone=m8; fi ;;
  *) usage ;;
esac
pkg=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
root=$(git -C "$pkg" rev-parse --show-toplevel)
export PYTHONDONTWRITEBYTECODE=1
gateway="$root/ros_pkgs/hn_gateway"
. "$pkg/test/sim_paths.sh"
export PYTHONPATH="$root/runtime:$pkg:$gateway:${PYTHONPATH:-}"
python3 -B -m pytest -p no:cacheprovider -q "$pkg/test" "$gateway/test"
if [[ $milestone == m3[23456] ]]; then node "$gateway/test/test_m32_ui.mjs"; fi
if [[ $milestone == m3[456] ]]; then node "$gateway/test/test_m34_diagnostics.mjs"; fi
if [[ $milestone == m36 ]]; then
    node "$gateway/test/test_m36_ui.mjs"
    node "$gateway/test/test_m42_ui.mjs"
    node "$gateway/test/test_m48_handoff.mjs"
    node "$gateway/test/test_report_client.mjs"
    node "$gateway/test/test_nav_failure.mjs"
fi
if [[ $milestone == m3[3456] ]]; then
    node "$gateway/test/test_m33_events.mjs"
    node "$gateway/test/test_m33_display.mjs"
fi
if [[ ${1:-} == --mock ]]; then exit 0; fi

base=${ROS_DOMAIN_ID:-91}
if [[ ! $base =~ ^[1-9][0-9]?$ ]] || ((base > 96)); then
    echo "Choose ROS_DOMAIN_ID from 1 to 96. Reserve one local domain for M8/M9, three consecutive for M10/M11, four for M5." >&2
    exit 2
fi
declare -A runs=([compound]=1 [patrol]=5 [library]=3)
stage=${milestone#m}
# M24 and M25 use independent profiles of the planar campus graph.
if [[ $milestone == m24 || $milestone == m25 ]]; then stage=9; fi
if [[ $milestone == m26 || $milestone == m3[23456] ]]; then stage=10; fi
if [[ ( $milestone == m2[56] || $milestone == m3[23456] ) && $# == 0 ]] && ((base + ${#trials[@]} - 1 > 99)); then
    echo "Reserve ${#trials[@]} consecutive local ${milestone^^} domains ending at or before 99." >&2
    exit 2
fi
if ((stage >= 12)); then
    needed=${#trials[@]}
    if [[ $milestone == m12 ]]; then
        if (( $# == 3 )); then runs[$2]=$3; fi
        needed=0
        for trial in "${trials[@]}"; do needed=$((needed + runs[$trial])); done
    elif ((stage >= 15)); then
        needed=$((needed * repeats))
    fi
    if ((base + needed - 1 > 99)); then
        echo "Reserve $needed consecutive local ${milestone^^} domains ending at or before 99." >&2
        exit 2
    fi
fi
work=$(mktemp -d "${TMPDIR:-/tmp}/hn-$milestone.XXXXXXXX")
echo "${milestone^^} build and reports: $work"
revision=44c6847207db06d232d8eee19bccab473123f815
nav=ros_pkgs/hn_nav2_sim/config/nav2_params.yaml
paths=(ros_pkgs/hn_interfaces ros_pkgs/hn_robot_state policies/route_walk "$nav")
if [[ ${1:-} == --physics ]]; then
    paths+=(policies/urdf_v1 tools/map/synthetic_hfield_scene.py description/hn_v1_hyper)
elif ((stage >= 10)); then
    paths+=(policies/urdf_v1 description/hn_v1_hyper sim_scenes/pair360_map_v3/checksums.json)
fi
git -C "$root" archive "$revision" "${paths[@]}" | tar -x -C "$work"
cd "$work"
manifest_args=()
if [[ $milestone == m3[356] ]]; then manifest_args=("--$milestone"); fi
if [[ $milestone == m36 ]]; then manifest_args+=(--board "$board" --policy "$policy"); fi
if [[ $milestone == m3[23456] ]]; then python3 -B "$pkg/test/m32_bundle.py" "$work" "${manifest_args[@]}"; fi
source /opt/ros/jazzy/setup.bash
export ROS_LOG_DIR="$work/ros-log" ROS_HOME="$work/ros-home"
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
packages=(ros_pkgs/hn_interfaces "$root/ros_pkgs/hn_sim_interfaces" "$root/ros_pkgs/hn_motion_guard" "$pkg" "$gateway")
PYTHONDONTWRITEBYTECODE= colcon build --base-paths "${packages[@]}" --packages-up-to hn_patrol hn_gateway --cmake-args --no-warn-unused-cli -DHN_BUILD_M5=ON
source "$work/install/local_setup.bash"
. "$root/tools/fastdds_sim.sh"
export PYTHONPATH="$work/policies/route_walk:$work/ros_pkgs/hn_robot_state:$PYTHONPATH"
hn_patrol_use_nav2_prefix
export_actor() {
    "${HN_ACTOR_PYTHON:-python3}" -B policies/route_walk/export_actor.py policies/urdf_v1/policy_io.yaml \
        policies/urdf_v1/pretrained/hn_hyperv1_rough_lidar_model_4999.pt "$work/actor.npz"
}
if ((stage >= 10)); then
    export MUJOCO_GL=disable OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
    export PYTHONPATH="$pkg/test:$gateway/test:$PYTHONPATH"
    export_actor
    if [[ $milestone == m26 || $milestone == m3[23456] ]]; then
        fw="$root/firmware/hn_control/test"
        TMPDIR="$work" bash "$fw/verify_sim.sh" | tee "$work/m22.log"
        build=$(sed -n 's/^M22 build and reports: //p' "$work/m22.log")
        export PYTHONPATH="$root/policies:$root/tools:$fw:$root/ros_pkgs/hn_device/test:$PYTHONPATH"
        tests=("$fw"/test_m23_*.py "$fw"/test_m26_*.py "$fw"/test_m271_*.py)
        demo=patrol
        port=8826
        if [[ $milestone == m3[23456] ]]; then
            python3 -B "$pkg/test/m32_bundle.py" "$work" --build "$build" "${manifest_args[@]}"
            tests+=("$fw"/test_m32_*.py)
            demo=complete
            port=8832
            if [[ $milestone == m3[3456] ]]; then
                tests+=("$fw"/test_m33_*.py)
                demo=${trials[0]}
                port=8833
            fi
            if [[ $milestone == m36 ]]; then
                demo=serve
                port=8836
                if (( route12 )); then demo=route12; fi
                if (( recovery )); then demo=survey; port=8842; fi
            fi
            if [[ $milestone == m3[56] ]]; then
                tests+=("$root"/runtime/test "$fw"/test_m39_*.py "$fw"/test_m35_*.py "$root"/policies/hn_policy/test/test_*.py)
            fi
        fi
        python3 -B -m pytest -p no:cacheprovider -q "${tests[@]}"
        export ROS_DOMAIN_ID=$base
        if (( contracts )); then
            python3 -B "$pkg/test/m38_guard_probe.py" | tee "$work/m38-guard.json"
        fi
        data=${HN_DATA_DIR:-"$HOME/hypernova-data"}
        if [[ $milestone == m35 ]]; then
            python3 -B "$fw/m35_trial.py" --root "$work" --data "$data" \
                --bridge "$build/native/loop_bridge" --output "$work/policy.json"
            ASAN_OPTIONS=detect_leaks=0 python3 -B "$fw/m35_trial.py" --root "$work" --data "$data" \
                --bridge "$build/sanitized/loop_bridge" --output "$work/policy-sanitized.json"
            cmp "$work/policy.json" "$work/policy-sanitized.json"
        fi
        console=(python3 -Bu "$gateway/test/sim_console.py" --nav2 "$work/$nav" --campus
            --map "$data/nav2_v3" --terrain "$data/pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml"
            --root "$work" --data "$data" --bridge "$build/native/$bridge_name")
        if [[ ${1:-} == --serve ]]; then
            if (( $# == 1 )); then set -- --serve --port "$port"; fi
            exec "${console[@]}" --work "$work" "--$milestone" "$demo" "$@"
        fi
        if (( route12 )); then
            exec python3 -Bu "$root/tools/m48_sim/route12.py" --root "$work" --out "$work/route12" --data "$data" "${route_args[@]}"
        fi
        if (( remote )); then
            console+=(--remote)
        fi
        if [[ $milestone == m33 ]]; then
            ASAN_OPTIONS=detect_leaks=0 python3 -B "$fw/m33_drive_check.py" --root "$work" --data "$data" \
                --build "$build" --output "$work/six-key"
            python3 -B "$pkg/test/m33_corridor.py" --data "$data" --output "$work/routes"
        fi
        audit=$milestone
        audit_args=()
        restart_args=()
        if [[ $milestone == m36 ]]; then restart_args=(--m36); fi
        if [[ $milestone == m3[45] ]]; then audit=m32; fi
        if [[ $milestone == m35 ]]; then audit_args=(--m35); fi
        for i in "${!trials[@]}"; do
            trial=${trials[i]}
            export ROS_DOMAIN_ID=$((base + i))
            folder="$work/$trial"
            if (( stability )) && [[ $trial == patrol ]]; then folder="$work/patrol-$((i+1))"; fi
            mkdir "$folder"
            "${console[@]}" --work "$folder" "--$milestone" "$trial" 2>&1 | tee "$folder/web.log"
            if [[ $trial == soak ]]; then continue; fi
            if (( recovery )) && [[ $trial == recover || $trial == mismatch ]]; then
                ASAN_OPTIONS=detect_leaks=0 python3 -B "$gateway/test/m42_audit.py" "$folder" \
                    --root "$work" --data "$data" --bridge "$build/sanitized/$bridge_name" --case "$trial"
                python3 -B "$gateway/test/m34_restart.py" "$folder" --m42
                continue
            fi
            ASAN_OPTIONS=detect_leaks=0 python3 -B "$gateway/test/${audit}_audit.py" "$folder" \
                --root "$work" --data "$data" --bridge "$build/sanitized/$bridge_name" "${audit_args[@]}"
            if [[ $milestone == m3[456] ]]; then
                python3 -B "$gateway/test/m34_restart.py" "$folder" "${restart_args[@]}"
            fi
        done
        if (( remote )); then
            # No parallel Nav2 graphs or injected failures in nominal replays.
            for fault in auto position manual; do
                case_name=patrol
                if [[ $fault == position ]]; then case_name=recover; fi
                folder="$work/link-$fault"
                mkdir "$folder"
                "${console[@]}" --work "$folder" --m36 "$case_name" --interrupt "$fault" 2>&1 | tee "$folder/web.log"
            done
        fi
        if (( stability )); then
            python3 -B "$gateway/test/m40_stability.py" "$work"
        fi
        if (( fault_support )); then
            support=(python3 -Bu "$fw/m271_trial.py" --root "$work" --data "$data" --output "$work/m271.json")
            "${support[@]}" --bridge "$build/native/loop_bridge"
            ASAN_OPTIONS=detect_leaks=0 "${support[@]}" --bridge "$build/sanitized/loop_bridge" --replay
            echo "M27.1 matching native and ASan/UBSan evidence: $work/m271.json"
        fi
        exit
    fi
    if [[ $milestone == m1[89] ]]; then
        # Reverse the first mode of every other pair.
        modes=(sync async async sync)
    fi
    failed=0
    queue_records=()
    for trial in "${trials[@]}"; do
        count=1
        args=(--case "$trial" --tracking reference)
        if [[ $milestone == m12 ]]; then
            args=(--case "$trial" --tracking margin)
            count=${runs[$trial]}
        elif ((stage >= 13)); then
            route=patrol
            if [[ $trial == library ]]; then route=library; fi
            disturbance=$trial
            freshness=latest
            if [[ $milestone == m20 ]]; then
                disturbance=combined13
            elif [[ $milestone == m19 && $trial == gap ]]; then
                disturbance=combined13
                freshness=gap
            elif [[ $milestone == m19 && $trial == edge ]]; then
                disturbance=delay120
                freshness=edge
            fi
            args=(--case "$route" --tracking margin --disturbance "$disturbance")
            if [[ $milestone != m13 ]]; then args+=(--timing); fi
            if ((stage >= 15)); then
                args+=(--settle-wait "$wait_ticks")
                if ((stage >= 16)); then args+=(--turn); fi
                if ((stage >= 17)); then args+=(--refine); fi
                if [[ $milestone == m20 ]]; then
                    args+=(--fastdds sync --freshness latest --queue-case "$trial")
                fi
                count=$repeats
            fi
        fi
        records=()
        for ((i=1; i<=count; i++)); do
            out="$work/$trial"
            run_args=("${args[@]}")
            if [[ $milestone == m1[89] ]]; then
                mode=${modes[(i-1)%4]}
                pair=$(((i+1)/2))
                out="$out-$mode-$pair"
                run_args+=(--fastdds "$mode")
                if [[ $milestone == m19 ]]; then run_args+=(--freshness "$freshness"); fi
                if [[ $mode == sync ]]; then
                    export RMW_FASTRTPS_PUBLICATION_MODE=SYNCHRONOUS
                else
                    export RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS
                fi
            elif ((count > 1 || stage >= 15)); then
                out="$out-$i"
            fi
            mkdir "$out"
            records+=("$out")
            export ROS_DOMAIN_ID=$base ROS_LOG_DIR="$out/ros-log" ROS_HOME="$out/ros-home"
            base=$((base+1))
            if python3 -Bu "$pkg/test/campus_gait.py" --root "$work" --work "$out" \
                --data "${HN_DATA_DIR:-$HOME/hypernova-data}" "${run_args[@]}" >"$out/log" 2>&1 &&
                grep '^PASS' "$out/log"; then
                echo "${milestone^^} report: $out/result.json"
            else
                status=$?
                tail -40 "$out/log" >&2
                if ((status >= 128 || stage < 12)); then exit "$status"; fi
                # Preserve the whole preselected batch, including holds and incomplete logs.
                failed=1
            fi
        done
        if [[ $milestone == m20 ]]; then
            queue_records+=("${records[@]}")
        elif [[ $milestone == m1[6-9] ]]; then
            python3 -B "$pkg/test/${audit}_audit.py" --name "$trial" "${records[@]}" >"$work/$audit.json" || failed=1
            echo "${milestone^^} report: $work/$audit.json"
        elif [[ $milestone == m15 ]]; then
            python3 -B "$pkg/test/settle_audit.py" --name "$trial" --wait-ticks "$wait_ticks" \
                "${records[@]}" >"$work/settle.json" || failed=1
            echo "M15 report: $work/settle.json"
        elif ((count > 1)); then
            summary="$work/${trial}_summary.json"
            python3 -B "$pkg/test/repeat_audit.py" --case "$trial" "${records[@]}" >"$summary" || {
                status=$?
                if ((status >= 128)); then exit "$status"; fi
                failed=1
            }
            echo "M12 batch report: $summary"
        fi
    done
    if [[ $milestone == m13 ]]; then
        python3 -B "$pkg/test/robustness_audit.py" "$work" "${trials[@]}" >"$work/robustness.json" || failed=1
        echo "M13 report: $work/robustness.json"
    elif [[ $milestone == m14 ]]; then
        python3 -B "$pkg/test/robustness_audit.py" --timing "$work" "${trials[@]}" >"$work/timing.json" || failed=1
        echo "M14 report: $work/timing.json"
    elif [[ $milestone == m20 ]]; then
        python3 -B "$pkg/test/queue_audit.py" "${queue_records[@]}" >"$work/queue.json" || failed=1
        echo "M20 report: $work/queue.json"
    fi
    exit "$failed"
fi
if [[ $milestone == m25 ]]; then
    export ROS_DOMAIN_ID=$base PYTHONPATH="$pkg/test:$PYTHONPATH"
    data=${HN_DATA_DIR:-"$HOME/hypernova-data"}
    console=(python3 -Bu "$gateway/test/sim_console.py" --nav2 "$work/$nav" --campus
        --map "$data/nav2_v3" --terrain "$data/pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml")
    if [[ ${1:-} == --serve ]]; then
        if (( $# == 1 )); then set -- --serve --port 8825; fi
        exec "${console[@]}" --work "$work" --m25 patrol "$@"
    fi
    for i in "${!trials[@]}"; do
        trial=${trials[i]}
        export ROS_DOMAIN_ID=$((base + i))
        mkdir "$work/$trial"
        "${console[@]}" --work "$work/$trial" --m25 "$trial" 2>&1 | tee "$work/$trial/web.log"
        python3 -B "$gateway/test/m25_audit.py" "$work/$trial"
    done
    exit
fi
if [[ $milestone == m8 || $milestone == m9 || $milestone == m24 ]]; then
    export ROS_DOMAIN_ID=$base PYTHONPATH="$pkg/test:$PYTHONPATH"
    console=(python3 -Bu "$gateway/test/sim_console.py" --nav2 "$work/$nav" --work "$work")
    report=web_trial
    if [[ $milestone == m9 || $milestone == m24 ]]; then
        data=${HN_DATA_DIR:-"$HOME/hypernova-data"}
        console+=(--campus --map "$data/nav2_v3" --terrain "$data/pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml")
        if [[ $milestone == m24 ]]; then
            console+=(--m24)
            if [[ $m24_case == --serve ]]; then
                if (( $# == 1 )); then set -- --serve --port 8824; fi
                exec "${console[@]}" "$@"
            fi
            "${console[@]}" --case "$m24_case" 2>&1 | tee "$work/web.log"
            python3 -B "$gateway/test/m24_audit.py" "$work"
            echo "M24 report: $work/m24.json"
            exit
        fi
        if [[ $1 == --serve && $# == 1 ]]; then set -- --serve --port 8797; fi
        report=campus_trial
    fi
    if [[ $1 == --serve ]]; then
        exec "${console[@]}" "$@"
    fi
    python3 -B "$gateway/test/ros_web_checks.py" -v
    "${console[@]}" 2>&1 | tee "$work/web.log"
    if [[ $milestone == m9 ]]; then
        for trial in no_keepout no_terrain; do
            if ! python3 -Bu "$pkg/test/campus_nav2.py" "$trial" >"$trial.log" 2>&1; then
                tail -40 "$trial.log" >&2
                exit 1
            fi
            grep '^PASS' "$trial.log"
        done
    fi
    echo "${milestone^^} report: $work/$report.json"
    exit 0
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
    export_actor
    python3 -B "$pkg/test/physics_replay.py" --root "$work" --input "$work/patrol.json" --output "$work/physics.json"
fi
