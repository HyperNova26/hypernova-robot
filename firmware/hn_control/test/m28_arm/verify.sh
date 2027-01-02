#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Optional CPU emulation. Requires arm-none-eabi-gcc, newlib, binutils and
# Python Unicorn 2.1.4. No installer, board access, HAL, ROS or flash step.
set -euo pipefail
if [[ $# != 2 ]]; then
    echo "Usage: bash verify.sh M22_BUILD NATIVE_RESULT_BIN" >&2
    exit 2
fi
here=$(cd "$(dirname "$0")" && pwd)
control=$(cd "$here/../.." && pwd)
link="$control/../hn_link"
work=$(cd "$1" && pwd)
motor="$work/firmware/nucleo-g474-motor-test"
native=$(realpath -e "$2")
mkdir "$work/m28_arm"
cd "$work/m28_arm"
export LC_ALL=C
arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -mfloat-abi=soft -ffp-contract=off \
    -std=c11 -Os -ffreestanding -nostdlib -ffunction-sections -fdata-sections \
    -Wall -Wextra -Wpedantic -Werror -I"$control/include" -I"$control/sim" -I"$link/include" -I"$motor/include" -I"$work" \
    "$control/test/m28_vectors.c" "$control"/src/*.c "$link"/src/*.c "$motor/src/go_m8010.c" \
    -T "$here/emulator.ld" -Wl,--gc-sections,-Map=vectors.map -lm -lc -lgcc -o vectors.elf
arm-none-eabi-size vectors.elf
arm-none-eabi-nm -S vectors.elf > symbols.txt
arm-none-eabi-objcopy -O binary -j .text vectors.elf code.bin
arm-none-eabi-objcopy -O binary -j .data vectors.elf data.bin
python3 -B "$here/run.py" "$native" "$(arm-none-eabi-gcc -dumpfullversion)"
cmp "$native" result.bin
sha256sum vectors.elf code.bin data.bin result.bin report.json > SHA256SUMS
