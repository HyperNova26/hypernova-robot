# SPDX-License-Identifier: Apache-2.0
# Source from the offline control tests. Every run owns a fresh directory.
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

# Set build and assets for the caller. Keep m22.log for earlier report tools.
hn_build_control_sim() {
    local tests=$1 out=$2
    export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MUJOCO_GL=disable
    TMPDIR="$out" bash "$tests/verify_sim.sh" --physics | tee "$out/m22.log"
    build=$(hn_sim_child_dir "$out" m22)
    assets=$(hn_sim_child_dir "$build" link)
}

hn_use_control_sim() {
    local repo=$1 tests=$2
    shift 2
    source /opt/ros/jazzy/setup.bash
    source "$assets/install/local_setup.bash"
    ln -s actor.npz "$assets/actor-4999.npz"
    export PYTHONPATH="$repo/runtime:$repo/policies:$repo/tools:$tests:$repo/ros_pkgs/hn_patrol/test:$repo/ros_pkgs/hn_device/test:$assets/policies/route_walk:${PYTHONPATH:-}"
    export ASAN_OPTIONS=detect_leaks=0
}
