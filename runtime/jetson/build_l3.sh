#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build the Linux ARM64 capture reader and a separate RX-only CAN adapter.
# No ROS libraries, device access, service registration, flashing or uploads.
set -euo pipefail
if [[ $# != 1 || -e $1 || -L $1 ]]; then
    echo 'Usage: bash runtime/jetson/build_l3.sh NEW_DIR' >&2
    exit 2
fi
here=$(cd "$(dirname "$0")" && pwd)
link="$here/../../firmware/hn_link"
cross=${HN_AARCH64_CC:-aarch64-linux-gnu-gcc}
[[ $("$cross" -dumpmachine) == aarch64*-linux-gnu ]] || { echo "Expected Linux ARM64 compiler" >&2; exit 1; }
mkdir -p "$1"
out=$(realpath "$1")
control="$link/../hn_control"
python3 -B "$here/../../tools/generate_hn_sim_limits.py" "$out/hn_sim_limits.h"
src=("$here/l3/observer.c" "$link/src/codec.c" "$control/src/hn_sim_guard.c")
flags=(-std=c11 -O2 -Wall -Wextra -Werror -Wpedantic -DHN_L3_OBSERVER
       -I"$control/include" -I"$out"
       -ffunction-sections -fdata-sections -Wl,--gc-sections -I"$link/include")
cc "${flags[@]}" "${src[@]}" -o "$out/native"
cc "${flags[@]}" -fsanitize=address,undefined -no-pie -g "${src[@]}" -o "$out/sanitized"
"$cross" "${flags[@]}" -static -march=armv8-a "${src[@]}" -o "$out/l3-observer"
readelf -h "$out/l3-observer" > "$out/elf.txt"
grep -q 'AArch64' "$out/elf.txt"
if readelf -lW "$out/l3-observer" | grep -E 'INTERP|DYNAMIC|RWE'; then
    echo "Unexpected dynamic loader or writable executable segment" >&2
    exit 1
fi
hn_check_rx_symbols() {
    local target=$1
    nm "$out/$target" > "$out/$target.symbols"
    grep -Eq ' [Tt] hn_decode$' "$out/$target.symbols"
    if grep -E ' (hn_(encode|apply|bind|receive|board_arm|uart_start|motor_encode|group_crc)|go_m8010_encode)$' "$out/$target.symbols"; then
        echo 'Unexpected drive or encoder symbol' >&2
        exit 1
    fi
}
export ASAN_OPTIONS=detect_leaks=0:halt_on_error=1 UBSAN_OPTIONS=halt_on_error=1
for target in native sanitized l3-observer; do
    hn_check_rx_symbols "$target"
    app=("$out/$target")
    if [[ $target == l3-observer ]]; then app=(qemu-aarch64 "${app[@]}"); fi
    python3 -IB "$here/l3/check.py" "${app[@]}" > "$out/$target.json"
    python3 -IB "$here/l3/check_stream.py" "${app[@]}" > "$out/$target.stream.json"
done
# The CAN binary is cross-built only. Never execute it in the SIM suite or
# include it in the passive replay bundle. Only the AF_UNIX fixture runs.
src+=("$here/l3/socketcan_rx.c")
flags+=(-DHN_L3_DATAGRAM)
"$cross" "${flags[@]}" -static -march=armv8-a "${src[@]}" -o "$out/l3-socketcan-rx"
flags+=(-DHN_L3_UNIX_TEST)
cc "${flags[@]}" "${src[@]}" -o "$out/rx-native"
cc "${flags[@]}" -fsanitize=address,undefined -no-pie -g "${src[@]}" -o "$out/rx-sanitized"
"$cross" "${flags[@]}" -static -march=armv8-a "${src[@]}" -o "$out/rx-arm64"
for target in l3-socketcan-rx rx-native rx-sanitized rx-arm64; do
    hn_check_rx_symbols "$target"
    if [[ $target == l3-socketcan-rx ]]; then
        readelf -h "$out/$target" > "$out/$target.elf.txt"
        grep -q 'AArch64' "$out/$target.elf.txt"
        continue
    fi
    app=("$out/$target")
    if [[ $target == rx-arm64 ]]; then app=(qemu-aarch64 "${app[@]}"); fi
    python3 -IB "$here/l3/check_datagram.py" "${app[@]}" > "$out/$target.json"
done
(cd "$out" && sha256sum native sanitized l3-observer l3-socketcan-rx rx-native rx-sanitized rx-arm64 > verified.sha256)
echo "PASS L3 Jetson observer, static Linux ARM64 under QEMU and native with sanitizers."
