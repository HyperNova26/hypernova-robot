#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# HYPER SIM only. No device, firmware image, external listener or motion grant.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=$(git -C "$here" rev-parse --show-toplevel)
patrol= firmware=
baseline="$root/artifacts/m34-readiness-1104c5e/acceptance.json"
while (( $# )); do
    case "$1" in
        --patrol) patrol=$(realpath -e "$2"); shift 2 ;;
        --firmware) firmware=$(realpath -e "$2"); shift 2 ;;
        --baseline) baseline=$(realpath -e "$2"); shift 2 ;;
        *) echo "Usage: $0 [--patrol M41_SIM_BUILD] [--firmware M38_ARM_BUILD] [--baseline M34_ACCEPTANCE_JSON]" >&2; exit 2 ;;
    esac
done
cd "$root"
data=$(realpath -e "${HN_DATA_DIR:-$HOME/hypernova-data}")
out=$(mktemp -d "${TMPDIR:-/tmp}/hn-m41.XXXXXXXX")
echo "M41 review: $out"
export PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=disable OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$root/runtime:$root/policies:${PYTHONPATH:-}"
fw="$root/firmware/hn_control/test"
p="$root/ros_pkgs/hn_patrol"
g="$root/ros_pkgs/hn_gateway"
python3 -B -m pytest -p no:cacheprovider -q "$root/tools/test/test_patrol_acceptance.py"
if [[ -z $firmware ]]; then
    bash "$fw/verify_runtime.sh" --contracts --arm | tee "$out/firmware.log"
    firmware=$(sed -n 's/^M38 build and reports: //p' "$out/firmware.log")
fi
if [[ -z $patrol ]]; then
    bash "$p/test/verify_sim.sh" --m41 | tee "$out/patrol.log"
    patrol=$(sed -n 's/^M36 build and reports: //p' "$out/patrol.log")
fi
[[ -f "$firmware/stops/summary.json" && -f "$patrol/m40.json" && -f "$patrol/return/restart.json" ]]
echo "M41 firmware: $firmware"
echo "M41 patrol: $patrol"
build=$(sed -n 's/^M22 build and reports: //p' "$patrol/m22.log")
(cd "$firmware" && sha256sum --quiet -c builds.sha256)
python3 -B tools/hn_sim/operators/verify.py --output "$out/ops.json"
python3 -B tools/hn_sim/localization/verify.py --data "$data" --output "$out/localization.json"
bash ros_pkgs/hn_device/test/verify_m34_bench.sh "$out/bench" "$patrol/patrol-1/bus.jsonl.gz"
source /opt/ros/jazzy/setup.bash
source "$patrol/install/local_setup.bash"
source "$root/tools/fastdds_sim.sh"
export PYTHONPATH="$p:$g:$p/sim:$g/sim:$root/ros_pkgs/hn_motion_guard/sim:$fw/../sim:$p/test:$g/test:$root/ros_pkgs/hn_motion_guard/test:$fw:$root/ros_pkgs/hn_device/test:$root/tools:$patrol/policies/route_walk:$patrol/ros_pkgs/hn_robot_state:$PYTHONPATH"
export ASAN_OPTIONS=detect_leaks=0:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1
for mode in native sanitized; do
    python3 -B "$fw/control_trials/policy_trial.py" --root "$patrol" --data "$data" \
        --bridge "$build/$mode/loop_bridge" --output "$out/policy-$mode.json"
done
args=()
if [[ -f $baseline ]]; then
    args+=(--baseline "$baseline")
else
    echo "No historical M34 report. Cumulative F01-F20 counts omitted."
fi
python3 -Bu "$here/evaluate.py" --root "$patrol" --firmware "$firmware" --review "$out" --data "$data" "${args[@]}"
