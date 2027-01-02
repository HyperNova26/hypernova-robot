#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Two alternative board configurations. Only one local receiver runs at a time.
set -eo pipefail
root=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)
base=${ROS_DOMAIN_ID:-61}
if [[ $# -lt 1 || $# -gt 2 || -e $1 || -L $1 || ! $base =~ ^[1-9][0-9]?$ ]] || ((base > 92)); then
    echo 'Usage: [ROS_DOMAIN_ID=1..92] bash tools/hn_sim/observer/verify_sim.sh NEW_DIR [R7_BUS_JSONL_GZ]' >&2
    exit 2
fi
replay=()
if [[ $# == 2 ]]; then replay+=("$(realpath -e "$2")"); fi
mkdir -p "$1"
work=$(realpath -e "$1")
control="$root/firmware/hn_control"
host="$root/runtime/jetson"
test="$root/ros_pkgs/hn_device/test"
here="$root/tools/hn_sim/observer"
export PYTHONDONTWRITEBYTECODE=1
echo "M43 SIM results in $work"
cd "$work"
python3 -B -m pytest -q -p no:cacheprovider "$control/boards/pcba_r7/pins"
python3 -B "$control/boards/pcba_r7/pins/generate.py" --output pins
bash "$control/boards/pcba_r7/arm/verify.sh" pins arm
bash "$host/build.sh" host
python3 -IB "$host/stage.py" --host host --pins pins --arm arm --output bundles
python3 -IB "$here/preflight.py" "$work"
bash "$test/verify_m34_bench.sh" replay "${replay[@]}" > replay.log 2>&1 || { cat replay.log >&2; exit 1; }
tail -1 replay.log
source /opt/ros/jazzy/setup.bash
source host/install/local_setup.bash
source "$root/tools/fastdds_sim.sh"
export ROS_HOME="$work/ros-home" ROS_LOG_DIR="$work/ros-log"
mkdir reports
for board in PCBA R7; do
    hash=$(python3 -IB -c 'import json, sys; print(json.load(open("bundles/index.json"))[sys.argv[1]])' "$board")
    for leg in FL FR RL RR; do
        export ROS_DOMAIN_ID=$base
        base=$((base+1))
        out="reports/${board}_$leg"
        python3 -B "$test/bench_graph.py" --board "$board" --leg "$leg" --output "$out.json" \
            --bundle "$work/bundles/$board" --sha256 "$hash" --capture "arm/${board,,}/observations.bin" \
            > "$out.log" 2>&1 || { cat "$out.log" >&2; exit 1; }
        tail -1 "$out.log"
    done
done
python3 -IB "$here/audit.py" "$work" "${replay[@]}"
