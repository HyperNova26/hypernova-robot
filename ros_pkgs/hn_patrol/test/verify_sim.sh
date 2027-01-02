#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# MOCK regression, isolated localhost Nav2 and offline physics.
set -eo pipefail

# Existing --serve commands bypass every regression and enter the live launcher.
for arg in "$@"; do
    if [[ $arg == --serve ]]; then
        script_dir=${BASH_SOURCE[0]%/*}
        if [[ $script_dir == "${BASH_SOURCE[0]}" ]]; then script_dir=.; fi
        exec /bin/bash "$script_dir/../sim/run.sh" "$@"
    fi
done
usage() {
    echo "       For --m36, --m42, --m48 or --route12, prefix with [--board R7|L3_SIM] [--policy CampusTrot|OmniTrot|HYPER4999]" >&2
    echo "Usage: bash test/verify_sim.sh [--mock|--physics|--web|--campus|--serve [--port PORT]]" >&2
    echo "       bash test/verify_sim.sh --m32 [complete|stall|mid|blocked|crossing|handoff|crc|--serve [--port PORT]]" >&2
    echo "       bash test/verify_sim.sh --m33 [pilot|freeze|disconnect|corridor] [--serve [--port PORT]]" >&2
    echo "       bash test/verify_sim.sh --m34 [complete|early|frame|scan|disconnect|crc]" >&2
    echo "       bash test/verify_sim.sh --m35 [handoff|complete|crc]" >&2
    echo "       bash test/verify_sim.sh --m36 [patrol|blocked|stall|missing|return|--serve [--port PORT]]" >&2
    echo "       bash test/verify_sim.sh --m38|--m39|--m40|--m41" >&2
    echo "       bash test/verify_sim.sh --route12 [--remote|--serve [--port PORT]]" >&2
    echo "       bash test/verify_sim.sh --m48|--timing-probe|--final-veto-probe [deadline|revoked]" >&2
    echo "       bash test/verify_sim.sh --m42 [recover|mismatch|--serve [--port PORT]]" >&2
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
    [[ $# == 0 || ( $# == 1 && $1 == --remote ) ]] || usage
    route_args=("$@")
    set -- --m36 patrol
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
    if (( $# )); then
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
if [[ ${1:-} == --m36 ]]; then
    shift
    milestone=m36
    trials=(patrol blocked stall missing return)
    if (( $# )); then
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
    if (( $# )); then
        [[ $1 =~ ^(pilot|freeze|disconnect|corridor)$ ]] || usage
        trials=("$1")
        shift
        (( $# == 0 )) || usage
    fi
elif [[ ${1:-} == --m32 ]]; then
    shift
    milestone=m32
    trials=(complete stall mid blocked crossing handoff crc)
    if (( $# )); then
        [[ $# == 1 && $1 =~ ^(complete|stall|mid|blocked|crossing|handoff|crc)$ ]] || usage
        trials=("$1")
        set --
    fi
fi
if [[ ${1:-} == --campus ]]; then
    shift
    milestone=m9
    (( $# == 0 )) || usage
fi
case "${1:-}" in
  --mock|--physics|"") (( $# <= 1 )) || usage ;;
  --web) (( $# == 1 )) || usage; milestone=m8 ;;
  *) usage ;;
esac
pkg=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
root=$(cd "$pkg/../.." && pwd)
export PYTHONDONTWRITEBYTECODE=1
gateway="$root/ros_pkgs/hn_gateway"
. "$pkg/sim/sim_paths.sh"
export PYTHONPATH="$root/runtime:$pkg:$pkg/sim:$gateway:$gateway/sim:${PYTHONPATH:-}"
python3 -B -m pytest -p no:cacheprovider -q "$pkg/test" "$gateway/test"
if [[ $milestone == m3[23456] ]]; then node "$gateway/test/web/test_console_controls.mjs"; fi
if [[ $milestone == m3[3456] ]]; then
    node "$gateway/test/web/test_console_history.mjs"
    node "$gateway/test/web/test_console_map.mjs"
fi
if [[ $milestone == m36 ]]; then
    node "$gateway/test/web/test_console_recovery.mjs"
    node "$gateway/test/web/test_report_client.mjs"
fi
if [[ ${1:-} == --mock ]]; then exit 0; fi

base=${ROS_DOMAIN_ID:-91}
if [[ ! $base =~ ^[1-9][0-9]?$ ]] || ((base > 96)); then
    echo "Choose ROS_DOMAIN_ID from 1 to 96. Reserve one local domain for web or campus checks, four for the default run." >&2
    exit 2
fi
stage=${milestone#m}
if [[ $milestone == m3[23456] ]]; then
    stage=10
    if ((base + ${#trials[@]} - 1 > 99)); then
        echo "Reserve ${#trials[@]} consecutive local ${milestone^^} domains ending at or before 99." >&2
        exit 2
    fi
fi
hn_prepare_workspace "$@"
if ((stage >= 10)); then
    export MUJOCO_GL=disable OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
    export_actor
    fw="$root/firmware/hn_control/test"
    TMPDIR="$work" bash "$fw/verify_sim.sh" | tee "$work/m22.log"
    build=$(sed -n 's/^M22 build and reports: //p' "$work/m22.log")
    export PYTHONPATH="$root/policies:$root/tools:$root/firmware/hn_control/sim:$fw:$root/ros_pkgs/hn_device/test:$PYTHONPATH"
    tests=("$fw"/test_motor_response.py "$fw"/test_drive_authority.py "$fw"/test_passive_support.py)
    python3 -B "$pkg/sim/sim_bundle.py" "$work" --build "$build" "${manifest_args[@]}"
    tests+=("$fw"/test_steering_gait.py)
    if [[ $milestone == m3[3456] ]]; then
        tests+=("$fw"/test_omni_gait.py)
    fi
    if [[ $milestone == m3[56] ]]; then
        tests+=("$root"/runtime/test "$fw"/test_host_feedback.py "$fw"/test_policy_*.py "$root"/policies/hn_policy/test/test_*.py)
    fi
    python3 -B -m pytest -p no:cacheprovider -q "${tests[@]}"
    export ROS_DOMAIN_ID=$base
    if (( contracts )); then
        python3 -B "$pkg/sim/guard_probe.py" | tee "$work/m38-guard.json"
    fi
    data=${HN_DATA_DIR:-"$HOME/hypernova-data"}
    if [[ $milestone == m35 ]]; then
        python3 -B "$fw/control_trials/policy_trial.py" --root "$work" --data "$data" \
            --bridge "$build/native/loop_bridge" --output "$work/policy.json"
        ASAN_OPTIONS=detect_leaks=0 python3 -B "$fw/control_trials/policy_trial.py" --root "$work" --data "$data" \
            --bridge "$build/sanitized/loop_bridge" --output "$work/policy-sanitized.json"
        cmp "$work/policy.json" "$work/policy-sanitized.json"
    fi
    console=(python3 -Bu "$gateway/sim/sim_console.py" --nav2 "$work/$nav" --campus
        --map "$data/nav2_v3" --terrain "$data/pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml"
        --root "$work" --data "$data" --bridge "$build/native/$bridge_name")
    if (( route12 )); then
        exec python3 -Bu "$root/tools/hn_sim/scenarios/route12.py" --root "$work" --out "$work/route12" --data "$data" "${route_args[@]}"
    fi
    if (( remote )); then
        console+=(--remote)
    fi
    if [[ $milestone == m33 ]]; then
        ASAN_OPTIONS=detect_leaks=0 python3 -B "$fw/control_trials/direction_check.py" --root "$work" --data "$data" \
            --build "$build" --output "$work/six-key"
        python3 -B "$pkg/sim/sim_scenarios/pilot_corridor.py" --data "$data" --output "$work/routes"
    fi
    case "$milestone" in
        m33) audit=pilot ;;
        m36) audit=patrol ;;
        *)   audit=mission ;;
    esac
    audit_args=()
    restart_args=()
    if [[ $milestone == m36 ]]; then restart_args=(--m36); fi
    if [[ $milestone == m35 ]]; then audit_args=(--m35); fi
    for i in "${!trials[@]}"; do
        trial=${trials[i]}
        export ROS_DOMAIN_ID=$((base + i))
        folder="$work/$trial"
        if (( stability )) && [[ $trial == patrol ]]; then folder="$work/patrol-$((i+1))"; fi
        mkdir "$folder"
        "${console[@]}" --work "$folder" "--$milestone" "$trial" 2>&1 | tee "$folder/web.log"
        if (( recovery )) && [[ $trial == recover || $trial == mismatch ]]; then
            ASAN_OPTIONS=detect_leaks=0 python3 -B "$gateway/sim/audits/recovery_audit.py" "$folder" \
                --root "$work" --data "$data" --bridge "$build/sanitized/$bridge_name" --case "$trial"
            python3 -B "$gateway/sim/audits/restart_audit.py" "$folder" --m42
            continue
        fi
        ASAN_OPTIONS=detect_leaks=0 python3 -B "$gateway/sim/audits/${audit}_audit.py" "$folder" \
            --root "$work" --data "$data" --bridge "$build/sanitized/$bridge_name" "${audit_args[@]}"
        if [[ $milestone == m3[456] ]]; then
            python3 -B "$gateway/sim/audits/restart_audit.py" "$folder" "${restart_args[@]}"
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
        python3 -B "$gateway/sim/audits/patrol_stability.py" "$work"
    fi
    exit
fi
if [[ $milestone == m8 || $milestone == m9 ]]; then
    export ROS_DOMAIN_ID=$base
    console=(python3 -Bu "$gateway/sim/sim_console.py" --nav2 "$work/$nav" --work "$work")
    report=web_trial
    if [[ $milestone == m9 ]]; then
        data=${HN_DATA_DIR:-"$HOME/hypernova-data"}
        console+=(--campus --map "$data/nav2_v3" --terrain "$data/pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml")
        report=campus_trial
    fi
    python3 -B "$gateway/test/ros_web_checks.py" -v
    "${console[@]}" 2>&1 | tee "$work/web.log"
    if [[ $milestone == m9 ]]; then
        for trial in no_keepout no_terrain; do
            if ! python3 -Bu "$pkg/sim/campus_nav2.py" "$trial" >"$trial.log" 2>&1; then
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
    if ! python3 -B "$pkg/sim/ros_patrol.py" --nav2 "$work/$nav" --output "$work/$case_name.json" \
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
    python3 -B "$pkg/sim/physics_replay.py" --root "$work" --input "$work/patrol.json" --output "$work/physics.json"
fi
