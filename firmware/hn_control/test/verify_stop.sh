#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# M23.1 standalone, deterministic, no device endpoints or ROS nodes.
set -eo pipefail
test_dir=$(cd "$(dirname "$0")" && pwd)
root=$(git -C "$test_dir" rev-parse --show-toplevel)
if [[ $# != 0 && ( $# != 2 || "$1" != "--replay" || ! -f "$2/summary.json" ) ]]; then
    echo "Usage: bash firmware/hn_control/test/verify_stop.sh [--replay REPORT_DIRECTORY]" >&2
    exit 2
fi
work=$(mktemp -d "${TMPDIR:-/tmp}/hn-m231.XXXXXXXX")
echo "M23.1 build and reports: $work"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MUJOCO_GL=disable
TMPDIR="$work" bash "$test_dir/verify_sim.sh" --physics | tee "$work/m22.log"
build=$(sed -n 's/^M22 build and reports: //p' "$work/m22.log")
assets=$(sed -n 's/^M2 build and logs: //p' "$work/m22.log")
source /opt/ros/jazzy/setup.bash
source "$assets/install/local_setup.bash"
ln -s actor.npz "$assets/actor-4999.npz"
export PYTHONPATH="$root/runtime:$root/policies:$root/tools:$test_dir:$root/ros_pkgs/hn_patrol/test:$root/ros_pkgs/hn_device/test:$assets/policies/route_walk:${PYTHONPATH:-}"
export ASAN_OPTIONS=detect_leaks=0
python3 -B -m pytest -q -p no:cacheprovider "$root/policies/hn_policy/test/test_session.py" "$test_dir"/test_m23*.py
trial=(python3 -B "$test_dir/m231_trial.py" --root "$assets")
if [[ $# == 0 ]]; then
    "${trial[@]}" --bridge "$build/native/loop_bridge" --out "$work/reports"
    "${trial[@]}" --bridge "$build/sanitized/loop_bridge" --replay --out "$work/reports"
    sha256sum "$build"/{native,sanitized}/loop_bridge > "$work/bridges.sha256"
    echo "M23.1 native and ASan/UBSan replay agree. Inspect the individual safety verdicts."
else
    "${trial[@]}" --bridge "$build/native/loop_bridge" --replay --out "$2"
fi
