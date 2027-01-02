#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Compile the receive-only objects. Link only at private emulator addresses.
set -euo pipefail
if [[ $# != 2 ]]; then
    echo "Usage: bash verify.sh PIN_DIR NEW_OUTPUT_DIR" >&2
    exit 2
fi
here=$(cd "$(dirname "$0")" && pwd)
root=$(git -C "$here" rev-parse --show-toplevel)
control="$root/firmware/hn_control"
link="$root/firmware/hn_link"
profiles=$(realpath -e "$1")
mkdir -p "$2"
out=$(realpath -e "$2")
[[ -z $(ls -A "$out") ]] || { echo 'Expected empty ARM output directory' >&2; exit 2; }
export LC_ALL=C PYTHONDONTWRITEBYTECODE=1
scratch=$(mktemp -d "${TMPDIR:-/tmp}/m43-arm.XXXXXXXX")
cd "$scratch"
# Regenerate from the checked-in pin tables before accepting any header as C.
python3 -B "$here/../pins/generate.py" --output "$scratch/pins"
for file in pins.json pcba.h r7.h; do cmp "pins/$file" "$profiles/$file"; done
rev=44c6847207db06d232d8eee19bccab473123f815
motor="$scratch/firmware/nucleo-g474-motor-test"
git -C "$root" archive "$rev" firmware/nucleo-g474-motor-test/{include/go_m8010.h,src/go_m8010.c} | tar -x
flags=(-ffunction-sections -fdata-sections -ffp-contract=off -Os -std=c11 -Wall -Wextra -Wpedantic -Werror
       -I"$here" -I"$control/include" -I"$control/bench" -I"$link/include" -I"$motor/include" -I.)
arm=(-mcpu=cortex-m4 -mthumb -mfloat-abi=soft -ffreestanding)
src=("$here/passive.c" "$control/bench/hn_bench_rx.c" "$control/src/hn_motor.c"
     "$link/src/mapping.c" "$motor/src/go_m8010.c")
for board in pcba r7; do
    mkdir "$board" "$out/$board"
    cd "$scratch/$board"
    cp "../pins/$board.h" profile.h
    gcc "${flags[@]}" -DHN_NATIVE -Wl,--gc-sections "${src[@]}" "$here/vectors.c" -o native
    ./native > native.bin
    arm-none-eabi-gcc "${arm[@]}" "${flags[@]}" -c "${src[@]}"
    arm-none-eabi-ld -r --gc-sections -u hn_m43_open -u hn_m43_dma ./*.o -o selected.o
    object="$out/$board/passive.o"
    arm-none-eabi-objcopy -G hn_m43_open -G hn_m43_dma selected.o "$object"
    arm-none-eabi-nm -S "$object" > "$out/$board/symbols.txt"
    arm-none-eabi-readelf -h -A "$object" > "$out/$board/abi.txt"
    arm-none-eabi-gcc "${arm[@]}" "${flags[@]}" -nostdlib "$here/vectors.c" "$object" \
        -T "$control/test/arm/emulator.ld" -Wl,--gc-sections,-e,hn_m43_vectors -lc -lgcc -o vectors.elf
    arm-none-eabi-nm -S vectors.elf > symbols.txt
    arm-none-eabi-objcopy -O binary -j .text vectors.elf code.bin
    arm-none-eabi-objcopy -O binary -j .data vectors.elf data.bin
    cd "$scratch"
done
cp "$here/hn_m43_passive.h" "$out/"
python3 -B "$here/verify.py" "$out" "$rev" "$(arm-none-eabi-gcc -dumpfullversion)"
