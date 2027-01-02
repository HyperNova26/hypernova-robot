# SPDX-License-Identifier: Apache-2.0
# Source from the offline control tests. Every run owns a fresh directory.
source "$(dirname "${BASH_SOURCE[0]}")/../sim/build.sh"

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
    export PYTHONPATH="$repo/runtime:$repo/policies:$repo/tools:$tests:$repo/firmware/hn_control/sim:$repo/ros_pkgs/hn_patrol/sim:$repo/ros_pkgs/hn_motion_guard/sim:$repo/ros_pkgs/hn_device/test:$assets/policies/route_walk:${PYTHONPATH:-}"
    export ASAN_OPTIONS=detect_leaks=0
}
