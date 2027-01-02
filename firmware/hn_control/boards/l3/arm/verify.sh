#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build only a SIM image. No debug probe, flasher, serial port or CAN device.
set -euo pipefail
[[ $# == 2 && ! -e $2 && ! -L $2 ]] || { echo 'Usage: verify.sh PIN_DIR NEW_OUT' >&2; exit 2; }
here=$(cd "$(dirname "$0")" && pwd)
root=$(git -C "$here" rev-parse --show-toplevel)
control="$root/firmware/hn_control"
link="$root/firmware/hn_link"
pins=$(realpath -e "$1")
mkdir -p "$2"
out=$(realpath -e "$2")
export PYTHONDONTWRITEBYTECODE=1 LC_ALL=C
scratch=$(mktemp -d "${TMPDIR:-/tmp}/hn-l3.XXXXXXXX")
cd "$scratch"
python3 -B "$here/../pins/generate.py" --output pins
python3 -B "$root/tools/generate_hn_sim_limits.py" pins/hn_sim_limits.h
for name in l3_pins.h l3.json; do cmp "$pins/$name" "pins/$name"; done
motor=firmware/nucleo-g474-motor-test
git -C "$root" archive 44c6847207db06d232d8eee19bccab473123f815 "$motor"/{include/go_m8010.h,src/go_m8010.c} | tar -x
flags=(-DHN_L3_OBSERVER -std=c11 -Os -Wall -Wextra -Werror -Wpedantic -ffp-contract=off
       -fdata-sections -ffunction-sections -Wl,--gc-sections -I./pins -I"$control/include"
       -I"$control/bench" -I"$link/include" -I"$motor/include")
src=("$here/observer.c" "$control/bench/hn_l3_feedback.c" "$control/bench/hn_bench_rx.c"
     "$control/src/hn_motor.c" "$control/src/hn_sim_guard.c"
     "$link/src/mapping.c" "$link/src/codec.c" "$motor/src/go_m8010.c")
gcc "${flags[@]}" -DHN_NATIVE "${src[@]}" -o native
elf="$out/l3-observer.elf"
arm-none-eabi-gcc "${flags[@]}" -mthumb -mcpu=cortex-m4 -mfloat-abi=soft -ffreestanding \
    -nostdlib -T "$here/l3.ld" "$here/reset.S" "${src[@]}" -lc -lgcc -o "$elf"
arm-none-eabi-readelf -h -A "$elf" > "$out/abi.txt"
arm-none-eabi-nm -S "$elf" > "$out/symbols.txt"
cp pins/l3.json "$out/"
python3 -B "$here/verify.py" "$out" "$scratch/native"
