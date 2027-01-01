#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Offline M28–M31 and M37–M40. No board, bootloader, CAN/serial endpoint or DDS.
set -eo pipefail
milestone=m28
if [[ ${1:-} == --board ]]; then
    milestone=m29
    shift
elif [[ ${1:-} == --fault-stop ]]; then
    milestone=m30
    shift
elif [[ ${1:-} == --partial ]]; then
    milestone=m31
    shift
elif [[ ${1:-} == --handover ]]; then
    milestone=m37
    shift
elif [[ ${1:-} == --contracts ]]; then
    milestone=m38
    shift
fi
if [[ $# -gt 1 || ( $# == 1 && $1 != --arm ) ]]; then
    echo "Usage: bash firmware/hn_control/test/verify_runtime.sh [--board|--fault-stop|--partial|--handover|--contracts] [--arm]" >&2
    exit 2
fi
here=$(cd "$(dirname "$0")" && pwd)
root=$(git -C "$here" rev-parse --show-toplevel)
work=$(mktemp -d "${TMPDIR:-/tmp}/hn-$milestone.XXXXXXXX")
echo "${milestone^^} build and reports: $work"
export PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=disable OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
TMPDIR="$work" bash "$here/verify_sim.sh" --physics | tee "$work/m22.log"
build=$(sed -n 's/^M22 build and reports: //p' "$work/m22.log")
assets=$(sed -n 's/^M2 build and logs: //p' "$work/m22.log")
if [[ ${1:-} == --arm ]]; then
    bash "$here/m28_arm/verify.sh" "$build" "$build/native/vectors.bin"
else
    echo 'Cortex-M4 execution NOT_RUN (use --arm with the emulator installed)'
fi
source /opt/ros/jazzy/setup.bash
source "$assets/install/local_setup.bash"
ln -s actor.npz "$assets/actor-4999.npz"
export PYTHONPATH="$root/runtime:$root/policies:$root/tools:$here:$root/ros_pkgs/hn_patrol/test:$root/ros_pkgs/hn_device/test:$assets/policies/route_walk:${PYTHONPATH:-}"
export ASAN_OPTIONS=detect_leaks=0
sha256sum "$build"/{native,sanitized}/{loop_bridge,vectors.bin,runtime.jsonl,board.jsonl,support.jsonl,partial.jsonl} > "$work/builds.sha256"
if [[ $milestone == m37 || $milestone == m38 ]]; then
    git -C "$root" archive 44c6847207db06d232d8eee19bccab473123f815 sim_scenes/pair360_map_v3/checksums.json |
        tar -x -C "$assets"
    export PYTHONPATH="$root/ros_pkgs/hn_patrol:$root/ros_pkgs/hn_gateway:$root/ros_pkgs/hn_gateway/test:$PYTHONPATH"
    trial=(python3 -Bu "$here/m37_stop.py" --root "$assets" --data "${HN_DATA_DIR:-$HOME/hypernova-data}" --out "$work/stops")
    "${trial[@]}" --bridge "$build/native/loop_bridge"
    "${trial[@]}" --bridge "$build/sanitized/loop_bridge" --replay
    echo "M37 native and ASan/UBSan evidence matched. See physical outcomes in $work/stops/summary.json"
    if [[ $milestone == m38 ]]; then
        python3 -B -m pytest -q -p no:cacheprovider "$here"/test_m26_loop.py "$here"/test_m35_*.py "$here"/test_m38_*.py "$here"/test_m39_*.py "$root"/runtime/test \
            "$root"/ros_pkgs/hn_gateway/test/test_m38_*.py "$root"/ros_pkgs/hn_patrol/test/test_m38_*.py
        for trial in m38_contracts m38_faults m40_reversal; do
            for variant in native sanitized; do
                python3 -Bu "$here/$trial.py" --root "$assets" --data "${HN_DATA_DIR:-$HOME/hypernova-data}" \
                    --bridge "$build/$variant/loop_bridge" --out "$work/$trial-$variant.json"
            done
            cmp "$work/$trial-native.json" "$work/$trial-sanitized.json"
        done
        echo "M38 contracts, faults and M40 reversal evidence matched in $work"
    fi
    exit 0
fi
if [[ $milestone == m31 ]]; then
    trial=(python3 -Bu "$here/m31_partial.py" --root "$assets" --out "$work/partials")
    "${trial[@]}" --bridge "$build/native/loop_bridge"
    "${trial[@]}" --bridge "$build/sanitized/loop_bridge" --replay
    python3 -Bu "$here/m31_verify.py" "$work/partials"
    echo "M31 native and ASan/UBSan evidence matched. See physical outcomes in $work/partials/summary.json"
    exit 0
fi
if [[ $milestone == m30 ]]; then
    trial=(python3 -Bu "$here/m30_stop.py" --root "$assets" --out "$work/stops")
    "${trial[@]}" --bridge "$build/native/loop_bridge"
    "${trial[@]}" --bridge "$build/sanitized/loop_bridge" --replay
    python3 -Bu "$here/m30_audit.py" "$work/stops"
    echo "M30 native and ASan/UBSan evidence matched. See physical outcomes in $work/stops/summary.json"
    exit 0
fi
trial=(python3 -Bu "$here/m28_watchdog.py" --root "$assets" --out "$work/reports")
"${trial[@]}" --bridge "$build/native/loop_bridge"
"${trial[@]}" --bridge "$build/sanitized/loop_bridge" --replay
echo "M28 native and ASan/UBSan evidence matched. See individual physical outcomes in $work/reports/summary.json"
if [[ $milestone == m29 ]]; then
    trial=(python3 -Bu "$here/m29_faults.py" --root "$assets" --out "$work/peripherals")
    "${trial[@]}" --bridge "$build/native/loop_bridge"
    "${trial[@]}" --bridge "$build/sanitized/loop_bridge" --replay
    echo "M29 native and ASan/UBSan evidence matched. See physical outcomes in $work/peripherals/summary.json"
fi
