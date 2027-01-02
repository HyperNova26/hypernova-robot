#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build the protocol in an isolated workspace, without devices or a ROS graph.
hn_protocol_workspace() {
    local testing=$1 physics=$2
    pkg=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
    root=$(git -C "$pkg" rev-parse --show-toplevel)
    revision=44c6847207db06d232d8eee19bccab473123f815
    git -C "$root" cat-file -e "$revision^{commit}" || {
        echo "기준 커밋이 필요합니다. 저장소에서 git fetch origin main을 실행하십시오." >&2
        exit 1
    }
    work=$(mktemp -d "${TMPDIR:-/tmp}/hn-link.XXXXXXXX")
    echo "M2 build and logs: $work"
    paths=(ros_pkgs/hn_interfaces)
    if [[ $physics == 1 ]]; then
        paths+=(policies/route_walk tools/map/synthetic_hfield_scene.py policies/urdf_v1 description/hn_v1_hyper)
    fi
    git -C "$root" archive "$revision" "${paths[@]}" | tar -x -C "$work"
    cd "$work"
    source /opt/ros/jazzy/setup.bash
    export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
    colcon build --base-paths ros_pkgs/hn_interfaces "$pkg" --packages-up-to hn_device_protocol \
        --cmake-args "-DBUILD_TESTING=$testing"
    source "$work/install/local_setup.bash"
}

if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
    set -eo pipefail
    [[ $# == 0 ]] || { echo "Usage: bash sim/build.sh" >&2; exit 2; }
    hn_protocol_workspace OFF 0
fi
