#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# No device bindings. The resulting files never enter the observer bundle.
set -euo pipefail
[[ $# == 1 && ! -e $1 && ! -L $1 ]] || { echo "Usage: build_drive.sh NEW_DIR" >&2; exit 2; }
root=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)
control="$root/firmware/hn_control"
arm="$control/boards/l3/arm"
link="$root/firmware/hn_link"
cross=${HN_AARCH64_CC:-aarch64-linux-gnu-gcc}
[[ $("$cross" -dumpmachine) == aarch64*-linux-gnu ]]
mkdir -p "$1"
out=$(realpath -e "$1")
scratch=$(mktemp -d "$out/build.XXXXXXXX")
cd "$scratch"
motor=firmware/nucleo-g474-motor-test
git -C "$root" archive 44c6847207db06d232d8eee19bccab473123f815 "$motor"/{include/go_m8010.h,src/go_m8010.c} | tar -x
python3 -B "$root/tools/generate_hn_sim_limits.py" hn_sim_limits.h
flags=(-DHN_L3_SIM_DRIVE -std=c11 -Os -Wall -Wextra -Werror -Wpedantic -ffp-contract=off
       -fdata-sections -ffunction-sections -Wl,--gc-sections -I. -I"$control/include" -I"$arm" -I"$link/include")
common=("$control/src/hn_sim_guard.c" "$link/src/codec.c")
arm-none-eabi-gcc "${flags[@]}" -mthumb -mcpu=cortex-m4 -mfloat-abi=soft -ffreestanding \
    -nostdlib -T "$arm/l3.ld" "$arm/reset.S" "$arm/drive_sim.c" "${common[@]}" \
    "$control"/src/hn_{board,control,fdcan,motor,runtime,serial,support,uart}.c \
    "$link"/src/{mapping,receiver}.c -I"$motor/include" "$motor/src/go_m8010.c" \
    -lc -lgcc -o "$out/l3-drive-sim.elf"
host=("$root/runtime/jetson/l3/sim_adapter.c" "${common[@]}")
"$cross" "${flags[@]}" -march=armv8-a -static "${host[@]}" -o "$out/jetson-sim"
cc "${flags[@]}" -fsanitize=address,undefined -fno-sanitize-recover=all -no-pie \
    "${host[@]}" -o "$out/jetson-sanitized"
