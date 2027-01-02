#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build only host-side native and instrumented SIM bridges in a fresh workspace.
# The regression runner sources this file to share build settings and paths.
hn_new_sim_workspace() {
    local parent
    parent=$(realpath -e "${TMPDIR:-/tmp}") || return 1
    mktemp -d "$parent/hn-$1.XXXXXXXX"
}

# Resolve a nested mktemp directory directly, independent of human log wording.
hn_sim_child_dir() {
    local matches=("$1/hn-$2."????????)
    if [[ ${#matches[@]} != 1 || ! -d ${matches[0]} || -L ${matches[0]} ]]; then
        echo "Expected one hn-$2 build under $1" >&2
        return 1
    fi
    printf '%s\n' "${matches[0]}"
}

hn_build_bridges() {
    local root=$1 work=$2 testing=$3 motor=firmware/nucleo-g474-motor-test
    local mode link
    local -a flags
    shift 3
    cd "$work"
    python3 -B "$root/tools/generate_hn_sim_limits.py" "$work/hn_sim_limits.h"
    TMPDIR="$work" bash "$@" | tee protocol.log
    link=$(hn_sim_child_dir "$work" link)
    source /opt/ros/jazzy/setup.bash
    source "$link/install/local_setup.bash"
    for mode in native sanitized; do
        flags=()
        if [[ $mode == sanitized ]]; then flags+=(-DHN_SANITIZE=ON); fi
        cmake -S "$root/firmware/hn_control/sim" -B "$mode" -DGO_DIR="$work/$motor" -DLIMIT_DIR="$work" \
            -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING="$testing" "${flags[@]}"
        cmake --build "$mode" --parallel "${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
    done
}

hn_prepare_motor() {
    local root=$1 work=$2 revision=44c6847207db06d232d8eee19bccab473123f815
    local motor=firmware/nucleo-g474-motor-test
    local -a pinned=("$motor/include/go_m8010.h" "$motor/src/go_m8010.c" "${@:3}")
    git -C "$root" archive "$revision" "${pinned[@]}" | tar -x -C "$work"
    (cd "$work" && sha256sum "${pinned[@]}" > go.sha256)
}

if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
    set -eo pipefail
    if (( $# )); then
        echo "Usage: bash firmware/hn_control/sim/build.sh" >&2
        exit 2
    fi
    root=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)
    work=$(hn_new_sim_workspace m22)
    echo "M22 build and reports: $work"
    hn_prepare_motor "$root" "$work"
    hn_build_bridges "$root" "$work" OFF "$root/ros_pkgs/hn_device_protocol/sim/build.sh"
fi
