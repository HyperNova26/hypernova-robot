#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# No flash target. Execute only in an emulated Cortex-M4 with register fixtures.
set -euo pipefail
[[ $# == 2 && ! -e $2 ]] || { echo 'Usage: verify.sh M46_ARM_DIR NEW_OUT' >&2; exit 2; }
here=$(cd "$(dirname "$0")" && pwd)
root=$(git -C "$here" rev-parse --show-toplevel)
control="$here/.."
link="$root/firmware/hn_link"
drivers=$(realpath -e "${HN_STM32_DRIVERS:?set HN_STM32_DRIVERS to the STM32CubeG4 Drivers directory}")
hal="$drivers/STM32G4xx_HAL_Driver"
arm=$(realpath -e "$1")
mkdir -p "$2"
out=$(realpath -e "$2")
export PYTHONDONTWRITEBYTECODE=1 LC_ALL=C
cd "$(mktemp -d "${TMPDIR:-/tmp}/hn-rx.XXXXXXXX")"
python3 -B "$here/../m46_pins/generate.py" --output pins
python3 -B "$root/tools/generate_hn_sim_limits.py" pins/hn_sim_limits.h
motor=firmware/nucleo-g474-motor-test
git -C "$root" archive 44c6847207db06d232d8eee19bccab473123f815 "$motor"/{include/go_m8010.h,src/go_m8010.c} | tar -x
build_image() {
    local elf="$out/$1.elf" symbols="$out/$2" image="$out/$3"
    shift 3
    arm-none-eabi-gcc -std=c11 -mthumb -mcpu=cortex-m4 -mfloat-abi=soft -O2 -ffreestanding -ffp-contract=off \
      -Wall -Wextra -Werror -nostdlib -fdata-sections -ffunction-sections -Wl,--gc-sections \
      -DHN_L3_OBSERVER -DSTM32G474xx -I"$here" -I./pins -I"$link/include" -I"$motor/include" \
      -I"$control/include" -I"$control/m34_bench" \
      -isystem "$drivers/CMSIS/Include" -isystem "$drivers/CMSIS/Device/ST/STM32G4xx/Include" \
      -isystem "$hal/Inc" -T "$here/rx.ld" "$here/../m46_arm/reset.S" "$here/receive.c" \
      "$@" "$control/m34_bench/hn_bench_rx.c" \
      "$control/src/hn_motor.c" "$control/src/hn_sim_guard.c" "$link/src/mapping.c" \
      "$hal/Src/stm32g4xx_hal_fdcan.c" "$link/src/codec.c" "$motor/src/go_m8010.c" -lc -lgcc -o "$elf"
    arm-none-eabi-nm -S "$elf" > "$symbols"
    arm-none-eabi-objcopy -O binary "$elf" "$image"
}

build_image l3-rx symbols.txt rx.bin "$control/m34_bench/hn_l3_feedback.c"
build_image leg-diagnostic leg-symbols.txt leg.bin -DHN_L3_LEG_DIAGNOSTIC "$here/leg_diagnostic.c"
python3 -B "$here/emulate.py" "$arm" "$out"
python3 -B "$here/emulate_leg.py" "$arm" "$out"
