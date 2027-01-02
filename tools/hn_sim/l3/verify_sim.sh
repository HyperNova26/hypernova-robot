#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build and exercise the L3 receive chain. Only the diagnostic graph uses local DDS.
set -eo pipefail
if [[ $# -lt 1 || $# -gt 3 || -e $1 || -L $1 || ! ${3-R7} =~ ^(R7|L3_SIM)$ ]]; then
    echo "Usage: bash tools/hn_sim/l3/verify_sim.sh NEW_DIR [BUS.jsonl.gz [R7|L3_SIM]]" >&2
    exit 2
fi
root=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)
fw="$root/firmware/hn_control"
here="$root/tools/hn_sim/l3"
jet="$root/runtime/jetson"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-86}
[[ $ROS_DOMAIN_ID =~ ^[1-9][0-9]?$ ]] || { echo "Use a dedicated ROS domain 1..99" >&2; exit 2; }
extra=()
if [[ $# -ge 2 ]]; then extra=(--bus "$(realpath -e "$2")"); fi
mkdir -p "$1"
work=$(realpath "$1")
echo "L3 SIM work directory $work"
python3 -B -m pytest -q -p no:cacheprovider "$fw/boards/l3/pins" "$fw/boards/pcba_r7/pins" "$root/tools/test/test_offline.py"
python3 -IB "$fw/boards/l3/pins/generate.py" --output "$work/pins"
bash "$jet/build_l3.sh" "$work/jetson"
bash "$fw/boards/l3/arm/verify.sh" "$work/pins" "$work/arm"
if [[ -n ${HN_STM32_DRIVERS:-} ]]; then
    bash "$fw/boards/l3/rx/verify.sh" "$work/arm" "$work/rx"
fi
python3 -B "$here/verify.py" "$work" "${extra[@]}" --board "${3-R7}"
bash "$here/build_drive.sh" "$work/drive"
ASAN_OPTIONS=detect_leaks=0:halt_on_error=1 python3 -B "$here/verify_drive.py" "$work" "${extra[@]}"
source /opt/ros/jazzy/setup.bash
source "$root/tools/fastdds_sim.sh"
export ROS_HOME="$work/ros-home" ROS_LOG_DIR="$work/ros-log"
python3 -B "$here/diagnostics.py" "$work"
