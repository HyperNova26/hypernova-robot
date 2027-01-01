#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Localhost and recorded SIM evidence only. The resulting acceptance verdict remains FAILED.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=$(git -C "$here" rev-parse --show-toplevel)
archive="$root/artifacts"
work=
while (( $# )); do
    case "$1" in
        --work) work=$(realpath -e "$2"); shift 2 ;;
        --archives) archive=$(realpath -e "$2"); shift 2 ;;
        *) echo "usage: $0 [--work M34_BUILD_DIR] [--archives EXTRACTED_ARCHIVES]" >&2; exit 2 ;;
    esac
done
m27="$archive/m27-acceptance-f3faa69"
m31="$archive/m31-partial-stop-d748a63/evidence/physics"
m33="$archive/m33-operations-c3b8c01"
for file in "$m27/acceptance.json" "$m31/summary.json" "$m33/SHA256SUMS"; do
    if [[ ! -f $file ]]; then
        echo "Missing $file. Run ros_pkgs/hn_patrol/test/verify_sim.sh --m34 for just the six new trials." >&2
        exit 2
    fi
done
out=$(mktemp -d "${TMPDIR:-/tmp}/hn-m34-review.XXXXXXXX")
echo "M34 review: $out"
patrol="$root/ros_pkgs/hn_patrol"
gateway="$root/ros_pkgs/hn_gateway"
fw="$root/firmware/hn_control/test"
data=$(realpath -e "${HN_DATA_DIR:-$HOME/hypernova-data}")
export PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=disable OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
if [[ ! $work ]]; then
    bash "$patrol/test/verify_sim.sh" --m34 | tee "$out/trials.log"
    work=$(sed -n 's/^M34 build and reports: //p' "$out/trials.log")
fi
build=$(sed -n 's/^M22 build and reports: //p' "$work/m22.log")
bridge="$build/sanitized/loop_bridge"
[[ -x $bridge && -f $work/m32-build.json && -f $work/crc/restart.json ]]
echo "M34 replay root: $work"
cd "$root"
bash ros_pkgs/hn_device/test/verify_m34_bench.sh "$out/bench" "$work/complete/bus.jsonl.gz"
python3 -B tools/m34_ops/verify.py --output "$out/ops.json"
python3 -B tools/m34_localization/verify.py --data "$data" --output "$out/localization.json"
# Only use the fixed historical files after checking the manifest itself.
(
    cd "$m33"
    echo '3f5e2e047f8e491553c733d8d258878db35493c73f72dc82a1dfa9bab045ee95  SHA256SUMS' | sha256sum -c -
    sha256sum --quiet -c SHA256SUMS
)
HN_M34_PILOT="$m33/evidence/pilot/m33.json" node "$gateway/test/test_m32_ui.mjs" | tee "$out/display.log"
for test in test_m33_display test_m33_events test_m34_diagnostics; do node "$gateway/test/$test.mjs"; done
source /opt/ros/jazzy/setup.bash
source "$work/install/local_setup.bash"
source "$root/tools/fastdds_sim.sh"
if [[ -n ${HN_NAV2_PREFIX:-} ]]; then
    prefix=$HN_NAV2_PREFIX
    export AMENT_PREFIX_PATH="$prefix:$AMENT_PREFIX_PATH" LD_LIBRARY_PATH="$prefix/lib:$prefix/../../../usr/lib:$LD_LIBRARY_PATH"
    export PYTHONPATH="$prefix/lib/python3.12/site-packages:$prefix/local/lib/python3.12/dist-packages:$PYTHONPATH"
fi
export PYTHONPATH="$patrol:$gateway:$patrol/test:$gateway/test:$root/ros_pkgs/hn_motion_guard/test:$root/runtime:$root/policies:$root/tools:$fw:$root/ros_pkgs/hn_device/test:$work/policies/route_walk:$root/tools/m27_sim:$work/ros_pkgs/hn_robot_state:$PYTHONPATH"
export ASAN_OPTIONS=detect_leaks=0:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1
bash "$here/replay_m27.sh" "$m27" "$work" "$data" "$bridge" "$out/m27"
python3 -B "$fw/m31_verify.py" "$m31"
python3 -B tools/m34_diagnostics/replay.py --m31 "$m31" --crc "$work/crc" --output "$out/diagnostics" --require-live
node tools/m34_diagnostics/view.mjs "$out/diagnostics"
python3 -B -m pytest -q -p no:cacheprovider "$here/test_assess.py"
python3 -Bu "$here/assess.py" --work "$work" --data "$data" --bridge "$bridge" --m33 "$m33" --review "$out"
