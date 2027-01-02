#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# A fresh, localhost-only acceptance run. Never starts a hardware target.
set -eo pipefail
usage() {
    echo "Usage: bash tools/m27_sim/verify_sim.sh [--driver PORT | --replay EVIDENCE M26_WORK SANITIZED_BRIDGE]" >&2
    exit 2
}
if (( $# )); then
    if [[ $1 == --driver ]]; then
        [[ $# == 2 && $2 =~ ^[1-9][0-9]{0,4}$ && $2 -le 65535 ]] || usage
        driver=$2
    elif [[ $1 == --replay ]]; then
        [[ $# == 4 && -d $2 && -d $3 && -x $4 ]] || usage
        replay=1
    else
        usage
    fi
fi
base=${ROS_DOMAIN_ID:-40}
[[ $base =~ ^[1-9][0-9]?$ && $base -le 69 ]] || usage
here=$(cd "$(dirname "$0")" && pwd)
root=$(git -C "$here" rev-parse --show-toplevel)
p="$root/ros_pkgs/hn_patrol"
g="$root/ros_pkgs/hn_gateway"
h="$root/ros_pkgs/hn_motion_guard"
fw="$root/firmware/hn_control/test"
data=$(realpath -m "${HN_DATA_DIR:-$HOME/hypernova-data}")
out=$(mktemp -d "${TMPDIR:-/tmp}/hn-m27.XXXXXXXX")
out=$(realpath "$out")
echo "M27 simulation build and reports: $out"
export HN_DATA_DIR="$data" TMPDIR="$out" PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MUJOCO_GL=disable
if [[ ${replay:-} ]]; then
    ev=$(realpath "$2")
    work=$(realpath "$3")
    bridge=$(realpath "$4")
else
    ev="$out/evidence"
    mkdir -p "$ev"/{bench,m22,m26}
    # Each child selects its own ROS overlay and validates the pinned assets.
    ROS_DOMAIN_ID=$base bash "$root/ros_pkgs/hn_device/test/verify_sim.sh" --bench --physics | tee "$out/m4.log"
    bench=$(sed -n 's/^M4 build and reports: //p' "$out/m4.log")
    cp "$bench"/reports/*.{csv,json} "$ev/bench/"
    ROS_DOMAIN_ID=$((base+16)) bash "$root/tools/m6_sim/verify_sim.sh" --full | tee "$out/m6.log"
    safety=$(sed -n 's/^M6 simulation build and reports: //p' "$out/m6.log")
    cp "$safety/rehearsal.json" "$ev/m6.json"
    ROS_DOMAIN_ID=$((base+17)) bash "$p/test/verify_sim.sh" --m26 | tee "$out/m26.log"
    work=$(sed -n 's/^M26 build and reports: //p' "$out/m26.log")
    build=$(sed -n 's/^M22 build and reports: //p' "$work/m22.log")
    bridge="$build/sanitized/loop_bridge"
    cp "$build/native/"{audit.json,events.jsonl,groups.jsonl} "$ev/m22/"
    cp -r "$work"/{patrol,crossing,scan,crc} "$ev/m26/"
    echo "M27 replay inputs: $ev $work $bridge"
fi
source /opt/ros/jazzy/setup.bash
source "$work/install/local_setup.bash"
. "$root/tools/fastdds_sim.sh"
if [[ -n ${HN_NAV2_PREFIX:-} ]]; then
    prefix=$(realpath "$HN_NAV2_PREFIX")
    export AMENT_PREFIX_PATH="$prefix:$AMENT_PREFIX_PATH"
    export LD_LIBRARY_PATH="$prefix/lib:$prefix/../../../usr/lib:$LD_LIBRARY_PATH"
    export PYTHONPATH="$prefix/lib/python3.12/site-packages:$prefix/local/lib/python3.12/dist-packages:$PYTHONPATH"
fi
export PYTHONPATH="$p:$g:$p/sim:$g/sim:$h/sim:$fw/../sim:$p/test:$g/test:$h/test:$root/runtime:$root/policies:$root/tools:$fw:$root/ros_pkgs/hn_device/test:$work/policies/route_walk:$work/ros_pkgs/hn_robot_state:$PYTHONPATH"
cd "$out"
if [[ ! ${replay:-} ]]; then
    export ROS_DOMAIN_ID=$((base+21)) ROS_HOME="$out/ros-home" ROS_LOG_DIR="$out/ros-log"
    HN_M27_GUARD_DOMAIN=$ROS_DOMAIN_ID python3 -B -m pytest -p no:cacheprovider -q \
        "$h/test/test_sim_ros.py" --junitxml="$ev/guard.xml"
    python3 -B -m pytest -p no:cacheprovider -q "$p/test/test_mission_acceptance.py" \
        "$g/test/test_operator_session.py" "$g/test/test_inspection_reports.py" "$p/test/test_integrated_restart.py" \
        "$p/test/test_engine.py::test_fault_clear_reconnect_never_implies_motion" \
        "$g/test/test_sim_gateway.py" "$g/test/test_sim_teleop.py" "$p/test/test_campus_inputs.py" \
        --junitxml="$ev/acceptance.xml"
    map="$data/nav2_v3"
    terrain="$data/pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml"
    python3 -B "$g/sim/m24_mock.py" --map "$map" --terrain "$terrain" --output "$ev/mock.json"
    if [[ ${driver:-} ]]; then
        # Start isolated servers in order. Never attach to an existing gateway.
        stop_server() {
            kill -INT "$server_pid" 2>/dev/null || true
            wait "$server_pid" || true
        }
        check_browser() {
            server_pid=$!
            trap stop_server EXIT
            local port i
            for i in {1..600}; do
                port=$(sed -n 's|^HYPER .*http://127\.0\.0\.1:\([0-9]*\)/$|\1|p' "$out/$1.log")
                [[ -z $port ]] || break
                kill -0 "$server_pid"
                sleep .1
            done
            [[ -n $port ]]
            python3 -Bu "$g/test/m27_browser.py" --port "$port" --driver "$driver" --output "$ev/$1" "${@:2}"
            stop_server
            trap - EXIT
        }
        python3 -Bu -m hn_gateway --demo --map "$map" --speed 1 --port 0 >"$out/browser.log" 2>&1 &
        check_browser browser
        mkdir "$out/browser-sim"
        ROS_DOMAIN_ID=$((base+30)) ROS_HOME="$out/browser-sim/ros-home" ROS_LOG_DIR="$out/browser-sim/ros-log" \
            python3 -Bu "$g/sim/sim_console.py" --nav2 "$work/ros_pkgs/hn_nav2_sim/config/nav2_params.yaml" \
            --work "$out/browser-sim" --campus --map "$map" --terrain "$terrain" --m25 patrol --serve --port 0 \
            >"$out/browser_sim.log" 2>&1 &
        check_browser browser_sim --sim
    fi
    for profile in m24 m25; do
        if [[ $profile == m24 ]]; then
            cases=(complete handoff stall)
        else
            cases=(patrol crossing localization scan frame)
        fi
        for trial in "${cases[@]}"; do
            folder="$ev/$profile/$trial"
            mkdir -p "$folder"
            args=(--m24 --case "$trial")
            if [[ $profile == m25 ]]; then args=(--m25 "$trial"); fi
            export ROS_DOMAIN_ID=$((ROS_DOMAIN_ID+1)) ROS_HOME="$folder/ros-home" ROS_LOG_DIR="$folder/ros-log"
            python3 -Bu "$g/sim/sim_console.py" --nav2 "$work/ros_pkgs/hn_nav2_sim/config/nav2_params.yaml" \
                --work "$folder" --campus --map "$map" --terrain "$terrain" "${args[@]}" 2>&1 | tee "$folder/web.log"
            python3 -B "$g/sim/${profile}_audit.py" "$folder"
        done
    done
fi
python3 -B -m pytest -p no:cacheprovider -q "$root/tools/test/test_acceptance.py"
ASAN_OPTIONS=detect_leaks=0 python3 -B "$here/acceptance.py" "$ev" \
    --work "$work" --data "$data" --bridge "$bridge" --output "$out/report"
