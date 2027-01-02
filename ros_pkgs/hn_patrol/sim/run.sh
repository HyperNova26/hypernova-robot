#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Interactive local SIM only. Batch scenarios and test runners live in ../test.
set -eo pipefail
usage() {
    echo "Usage: bash sim/run.sh [--campus|--m24|--m25|--m26|--m32|--m33 [pilot|corridor]] --serve [--port PORT]" >&2
    echo "       bash sim/run.sh [--board R7|L3_SIM] [--policy CampusTrot|OmniTrot|HYPER4999] --m36|--m42|--route12 --serve [--port PORT]" >&2
    exit 2
}

board=R7
policy=CampusTrot
bridge_name=loop_bridge
if [[ ${1:-} == --board || ${1:-} == --policy ]]; then
    if [[ $1 == --board ]]; then
        [[ ${2:-} =~ ^(R7|L3_SIM)$ ]] || usage
        board=$2
        if [[ $board == L3_SIM ]]; then bridge_name=loop_bridge_l3; fi
        shift 2
    fi
    if [[ ${1:-} == --policy ]]; then
        [[ ${2:-} =~ ^(CampusTrot|OmniTrot|HYPER4999)$ ]] || usage
        policy=$2
        shift 2
    fi
    [[ ${1:-} =~ ^--(m36|m42|route12)$ ]] || usage
fi

case "${1:-}" in
    --serve)   milestone=m8;  stage=8;  port=8796 ;;
    --campus)  milestone=m9;  stage=9;  port=8797; shift ;;
    --m24)     milestone=m24; stage=9;  port=8824; shift ;;
    --m25)     milestone=m25; stage=9;  port=8825; demo=patrol; shift ;;
    --m26)     milestone=m26; stage=10; port=8826; demo=patrol; shift ;;
    --m32)     milestone=m32; stage=10; port=8832; demo=complete; shift ;;
    --m33)
        milestone=m33; stage=10; port=8833; demo=pilot; shift
        if [[ ${1:-} == pilot || ${1:-} == corridor ]]; then demo=$1; shift; fi ;;
    --m36)     milestone=m36; stage=10; port=8836; demo=serve; shift ;;
    --m42)     milestone=m36; stage=10; port=8842; demo=survey; shift ;;
    --route12) milestone=m36; stage=10; port=8836; demo=route12; shift ;;
    *) usage ;;
esac
[[ ${1:-} == --serve ]] || usage
if (( $# != 1 )); then
    [[ $# == 3 && $2 == --port && $3 =~ ^[0-9]{1,5}$ && 10#$3 -le 65535 ]] || usage
    port=$3
fi
base=${ROS_DOMAIN_ID:-91}
if [[ ! $base =~ ^[1-9][0-9]?$ ]] || (( base > 96 )); then
    echo "Choose an unused local ROS_DOMAIN_ID from 1 to 96." >&2
    exit 2
fi

pkg=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
root=$(git -C "$pkg" rev-parse --show-toplevel)
gateway="$root/ros_pkgs/hn_gateway"
. "$pkg/sim/sim_paths.sh"
export PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$root/runtime:$pkg:$pkg/sim:$gateway:$gateway/sim:${PYTHONPATH:-}"
hn_prepare_workspace --serve
console=(python3 -Bu "$gateway/sim/sim_console.py" --nav2 "$work/$nav" --work "$work")
if (( stage >= 9 )); then
    data=${HN_DATA_DIR:-"$HOME/hypernova-data"}
    console+=(--campus --map "$data/nav2_v3" --terrain "$data/pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml")
fi
if (( stage >= 10 )); then
    export MUJOCO_GL=disable OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
    export_actor
    . "$root/firmware/hn_control/sim/build.sh"
    TMPDIR="$work" bash "$root/firmware/hn_control/sim/build.sh" | tee "$work/m22.log"
    build=$(hn_sim_child_dir "$work" m22)
    export PYTHONPATH="$root/policies:$root/tools:$root/firmware/hn_control/sim:$PYTHONPATH"
    if [[ $milestone == m3[236] ]]; then
        python3 -B "$pkg/sim/m32_bundle.py" "$work" --build "$build" "${manifest_args[@]}"
    fi
    console+=(--root "$work" --data "$data" --bridge "$build/native/$bridge_name")
fi
if [[ $milestone == m24 ]]; then
    console+=(--m24)
elif [[ -n ${demo:-} ]]; then
    console+=("--$milestone" "$demo")
fi
export ROS_DOMAIN_ID=$base
exec "${console[@]}" --serve --port "$port"
