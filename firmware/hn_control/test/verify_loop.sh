#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# M23 offline SIM. Build pinned M22, then start one in-memory controller per trial.
set -eo pipefail
test_dir=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$test_dir/../../.." && pwd)
if [[ $# != 0 && ( $# != 2 || "$1" != "--replay" || ! -f "$2/summary.json" ) ]]; then
    echo "Usage: bash firmware/hn_control/test/verify_loop.sh [--replay REPORT_DIRECTORY]" >&2
    exit 2
fi
source "$test_dir/sim_workspace.sh"
work=$(hn_new_sim_workspace "m23")
echo "M23 build and reports: $work"
hn_build_control_sim "$test_dir" "$work"
hn_use_control_sim "$root" "$test_dir"
python3 -B -m pytest -q -p no:cacheprovider "$test_dir/test_motor_response.py"
if [[ $# == 0 ]]; then
    python3 -B "$test_dir/control_trials/motor_trial.py" --root "$assets" --bridge "$build/native/loop_bridge" --out "$work/reports"
    python3 -B "$test_dir/control_trials/motor_trial.py" --root "$assets" --bridge "$build/sanitized/loop_bridge" --out "$work/sanitized"
    # Each summary includes the SHA-256 of every session, bus log and physics trace.
    cmp "$work/reports/summary.json" "$work/sanitized/summary.json"
    echo "M23 native and ASan/UBSan records match. See the per-case physical stop outcomes."
else
    python3 -B "$test_dir/control_trials/motor_trial.py" --root "$assets" --replay --out "$2"
fi
