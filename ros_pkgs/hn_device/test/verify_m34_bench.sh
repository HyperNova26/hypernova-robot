#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Host, recorded memory descriptors and freestanding objects only. No bus access.
set -eo pipefail
if [[ $# != 1 && $# != 2 ]]; then
    echo "Usage: bash verify_m34_bench.sh OUTPUT_DIR [R7_BUS_JSONL_GZ]" >&2
    exit 2
fi
here=$(cd "$(dirname "$0")"/m34_bench && pwd)
root=$(git -C "$here" rev-parse --show-toplevel)
revision=44c6847207db06d232d8eee19bccab473123f815
bus=()
if [[ $# == 2 ]]; then bus+=(--bus "$(realpath -e "$2")"); fi
mkdir -p "$1"
cd "$1"
if [[ -n "$(ls -A)" ]]; then echo "Expected empty output directory" >&2; exit 2; fi
out=$PWD
echo "M34 passive BENCH build and reports: $out"
motor=firmware/nucleo-g474-motor-test
git -C "$root" archive "$revision" ros_pkgs/hn_interfaces "$motor"/{include/go_m8010.h,src/go_m8010.c} | tar -x
control="$root/firmware/hn_control"
link="$root/firmware/hn_link"
mkdir arm
for src in "$control"/m34_bench/hn_bench_rx.c "$control"/src/{hn_uart,hn_motor}.c \
           "$link"/src/{mapping,receiver,codec}.c "$motor"/src/go_m8010.c; do
    arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -std=c11 -Os -ffreestanding -ffunction-sections -fdata-sections \
        -Wall -Wextra -Wpedantic -Werror -I"$control/include" -I"$link/include" -I"$motor/include" \
        -c "$src" -o "arm/$(basename "$src" .c).o"
done
# Keep only the two capture entry points and their dependencies. No boot image.
arm-none-eabi-ld -r --gc-sections -u hn_bench_open -u hn_bench_dma arm/*.o -o arm/passive.o
arm-none-eabi-nm arm/passive.o > arm/symbols.txt
arm-none-eabi-size arm/passive.o
source /opt/ros/jazzy/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-3}"
export PYTHONDONTWRITEBYTECODE=1
colcon build --base-paths ros_pkgs/hn_interfaces --cmake-args -DBUILD_TESTING=OFF
source "$out/install/local_setup.bash"
for mode in native sanitized; do
    flags=()
    if [[ $mode == sanitized ]]; then flags+=(-DHN_SANITIZE=ON); fi
    cmake -S "$here" -B "$mode" -DGO_DIR="$out/$motor" -DCMAKE_BUILD_TYPE=RelWithDebInfo "${flags[@]}"
    cmake --build "$mode" --parallel "$CMAKE_BUILD_PARALLEL_LEVEL"
    nm -C "$mode/bench_rx" > "$mode/symbols.txt"
done
export ASAN_OPTIONS=detect_leaks=0:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1
python3 -B "$here/verify.py" "${bus[@]}"
