#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Offline host executables and freestanding objects only. No device or ROS node.
set -eo pipefail
if [[ $# -gt 1 || ( $# -eq 1 && "$1" != "--physics" ) ]]; then
    echo "Usage: bash firmware/hn_control/test/verify_sim.sh [--physics]" >&2
    exit 2
fi
test_dir=$(cd "$(dirname "$0")" && pwd)
root=$(git -C "$test_dir" rev-parse --show-toplevel)
revision=44c6847207db06d232d8eee19bccab473123f815
source "$test_dir/sim_workspace.sh"
work=$(hn_new_sim_workspace "m22")
echo "M22 build and reports: $work"
cd "$work"
motor=firmware/nucleo-g474-motor-test
git -C "$root" archive "$revision" "$motor"/{include/go_m8010.h,src/go_m8010.c,test/test_go_m8010.c} |
    tar -x -C "$work"
sha256sum "$motor"/{include/go_m8010.h,src/go_m8010.c,test/test_go_m8010.c} > go.sha256
python3 -B "$root/tools/generate_hn_sim_limits.py" "$work/hn_sim_limits.h"
control="$root/firmware/hn_control"
if command -v arm-none-eabi-gcc >/dev/null; then
    for src in "$control"/src/*.c "$motor"/src/go_m8010.c; do
        arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -std=c11 -Os -ffreestanding \
            -Wall -Wextra -Wpedantic -Werror -I"$control/include" -I"$root/firmware/hn_link/include" \
            -I"$work" -I"$motor/include" -c "$src" -o "$(basename "$src" .c).o"
    done
    arm-none-eabi-size ./*.o
else
    echo "SKIP Cortex-M4 objects (arm-none-eabi-gcc unavailable)"
fi
# Build the actual host adapter against the pinned interface and exercise IF-12 first.
TMPDIR="$work" bash "$root/ros_pkgs/hn_device_protocol/test/verify_sim.sh" "$@" | tee protocol.log
link=$(hn_sim_child_dir "$work" link)
source /opt/ros/jazzy/setup.bash
source "$link/install/local_setup.bash"
trace=()
if [[ $# == 1 ]]; then trace+=("$link/trace.txt"); fi
for build in native sanitized; do
    flags=()
    if [[ $build == sanitized ]]; then flags+=(-DHN_SANITIZE=ON); fi
    cmake -S "$test_dir" -B "$build" -DGO_DIR="$work/$motor" -DLIMIT_DIR="$work" \
        -DCMAKE_BUILD_TYPE=RelWithDebInfo "${flags[@]}"
    cmake --build "$build" --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
    export ASAN_OPTIONS=detect_leaks=0
    "$build/test_go"
    "$build/test_motor"
    "$build/test_virtual_motor"
    "$build/test_control" "$build/events.jsonl"
    "$build/test_m26_reboot"
    "$build/test_serial"
    "$build/test_runtime" "$build/runtime.jsonl"
    "$build/test_fdcan"
    "$build/test_uart"
    "$build/test_board" "$build/board.jsonl"
    "$build/test_support" "$build/support.jsonl"
    "$build/test_support_evidence"
    "$build/test_partial" "$build/partial.jsonl"
    "$build/test_vectors" > "$build/vectors.bin"
    "$build/test_stop_monitor"
    "$build/host_replay" "$build/groups.jsonl" "${trace[@]}" | tee "$build/host.log"
done
cmp native/events.jsonl sanitized/events.jsonl
cmp native/groups.jsonl sanitized/groups.jsonl
cmp native/host.log sanitized/host.log
cmp native/runtime.jsonl sanitized/runtime.jsonl
cmp native/board.jsonl sanitized/board.jsonl
cmp native/support.jsonl sanitized/support.jsonl
cmp native/partial.jsonl sanitized/partial.jsonl
cmp native/vectors.bin sanitized/vectors.bin
python3 -B "$test_dir/audit.py" "$work/native" "$@"
echo "M22 SIM passed. Native and ASan/UBSan results match."
