#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Offline handover and controller contracts. No physical endpoints.
set -eo pipefail
milestone=m38
if [[ ${1:-} == --handover ]]; then
    milestone=m37
    shift
elif [[ ${1:-} == --contracts ]]; then
    shift
fi
if [[ $# -gt 1 || ( $# == 1 && $1 != --arm ) ]]; then
    echo "Usage: bash firmware/hn_control/test/verify_runtime.sh [--handover|--contracts] [--arm]" >&2
    exit 2
fi
here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/../../.." && pwd)
source "$here/sim_workspace.sh"
work=$(hn_new_sim_workspace "$milestone")
echo "${milestone^^} build and reports: $work"
hn_build_control_sim "$here" "$work"
if [[ ${1:-} == --arm ]]; then
    bash "$here/arm/verify.sh" "$build" "$build/native/vectors.bin"
else
    echo 'Cortex-M4 execution NOT_RUN (use --arm with the emulator installed)'
fi
hn_use_control_sim "$root" "$here"
sha256sum "$build"/{native,sanitized}/{loop_bridge,loop_bridge_l3,vectors.bin,runtime.jsonl,board.jsonl,support.jsonl,partial.jsonl} > "$work/builds.sha256"
python3 -B "$root/tools/sim_inputs.py" "$assets" sim_scenes/pair360_map_v3/checksums.json
export PYTHONPATH="$root/ros_pkgs/hn_patrol:$root/ros_pkgs/hn_gateway:$root/ros_pkgs/hn_gateway/sim:$PYTHONPATH"
trial=(python3 -Bu "$here/control_trials/fault_stop.py" --root "$assets" --data "${HN_DATA_DIR:-$HOME/hypernova-data}" --out "$work/stops")
"${trial[@]}" --bridge "$build/native/loop_bridge"
"${trial[@]}" --bridge "$build/sanitized/loop_bridge" --replay
echo "M37 native and ASan/UBSan evidence matched. See physical outcomes in $work/stops/summary.json"
if [[ $milestone == m38 ]]; then
    python3 -B -m pytest -q -p no:cacheprovider \
        "$here/test_drive_authority.py" "$here"/test_policy_*.py \
        "$here/test_feedback_status.py" "$here/test_host_feedback.py" "$root/runtime/test" \
        "$root/ros_pkgs/hn_gateway/test/test_stop_diagnostics.py" \
        "$root/ros_pkgs/hn_patrol/test/test_motion_assessment.py"
    # Retain the report names consumed by the acceptance and replay tools.
    for pair in control_contracts:m38_contracts fault_injection:m38_faults reversal:m40_reversal l3_closed_loop:l3_closed_loop; do
        script=${pair%:*}
        trial=${pair#*:}
        for variant in native sanitized; do
            python3 -Bu "$here/control_trials/$script.py" --root "$assets" --data "${HN_DATA_DIR:-$HOME/hypernova-data}" \
                --bridge "$build/$variant/loop_bridge" --out "$work/$trial-$variant.json"
        done
        cmp "$work/$trial-native.json" "$work/$trial-sanitized.json"
    done
    echo "M38 contracts, faults, M40 reversal and L3 live feedback matched in $work"
fi
