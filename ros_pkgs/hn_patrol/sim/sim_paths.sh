# SPDX-License-Identifier: Apache-2.0
# Source before creating the isolated SIM workspace or changing directories.
if [[ -n ${TMPDIR:-} && $TMPDIR != /* ]]; then
    TMPDIR=$(realpath -m -- "$TMPDIR")
fi
if [[ -n ${HN_DATA_DIR:-} ]]; then
    HN_DATA_DIR=$(realpath -m -- "$HN_DATA_DIR")
    export HN_DATA_DIR
fi
if [[ -n ${HN_NAV2_PREFIX:-} ]]; then
    HN_NAV2_PREFIX=$(realpath -m -- "$HN_NAV2_PREFIX")
fi
# Preserve a venv's Python symlink and leave bare commands to PATH lookup.
if [[ ${HN_ACTOR_PYTHON:-} == */* && $HN_ACTOR_PYTHON != /* ]]; then
    HN_ACTOR_PYTHON="$PWD/$HN_ACTOR_PYTHON"
fi

# Apply an optional separate Nav2 installation after sourcing the ROS overlays.
hn_patrol_use_nav2_prefix() {
    local prefix=${HN_NAV2_PREFIX:-}
    [[ -n $prefix ]] || return 0
    if [[ ! -d $prefix ]]; then
        echo "HN_NAV2_PREFIX directory not found: $prefix" >&2
        return 1
    fi
    export AMENT_PREFIX_PATH="$prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
    export LD_LIBRARY_PATH="$prefix/lib:$prefix/../../../usr/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    export PYTHONPATH="$prefix/lib/python3.12/site-packages:$prefix/local/lib/python3.12/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
}


# Both launchers build an isolated ROS overlay from the same pinned inputs.
# Keep work, nav and manifest_args available for the firmware build and launch.
hn_prepare_workspace() {
    local revision paths packages cmake_args
    work=$(mktemp -d "${TMPDIR:-/tmp}/hn-$milestone.XXXXXXXX")
    echo "${milestone^^} build and reports: $work"
    revision=44c6847207db06d232d8eee19bccab473123f815
    nav=ros_pkgs/hn_nav2_sim/config/nav2_params.yaml
    paths=(ros_pkgs/hn_interfaces ros_pkgs/hn_robot_state policies/route_walk "$nav")
    if [[ ${1:-} == --physics ]]; then
        paths+=(policies/urdf_v1 tools/map/synthetic_hfield_scene.py description/hn_v1_hyper)
    elif ((stage >= 10)); then
        paths+=(policies/urdf_v1 description/hn_v1_hyper sim_scenes/pair360_map_v3/checksums.json)
    fi
    git -C "$root" archive "$revision" "${paths[@]}" | tar -x -C "$work"
    cd "$work"
    manifest_args=()
    cmake_args=()
    if [[ ${1:-} == --serve ]]; then
        manifest_args+=(--serve)
        cmake_args+=(-DBUILD_TESTING=OFF)
    fi
    if [[ $milestone == m3[356] ]]; then manifest_args+=("--$milestone"); fi
    if [[ $milestone == m36 ]]; then manifest_args+=(--board "$board" --policy "$policy"); fi
    if [[ $milestone == m3[23456] ]]; then python3 -B "$pkg/sim/m32_bundle.py" "$work" "${manifest_args[@]}"; fi
    source /opt/ros/jazzy/setup.bash
    export ROS_LOG_DIR="$work/ros-log" ROS_HOME="$work/ros-home"
    export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
    packages=(ros_pkgs/hn_interfaces "$root/ros_pkgs/hn_sim_interfaces" "$root/ros_pkgs/hn_motion_guard" "$pkg" "$gateway")
    PYTHONDONTWRITEBYTECODE= colcon build --base-paths "${packages[@]}" --packages-up-to hn_patrol hn_gateway --cmake-args --no-warn-unused-cli -DHN_BUILD_M5=ON "${cmake_args[@]}"
    source "$work/install/local_setup.bash"
    . "$root/tools/fastdds_sim.sh"
    export PYTHONPATH="$work/policies/route_walk:$work/ros_pkgs/hn_robot_state:$PYTHONPATH"
    hn_patrol_use_nav2_prefix
}

export_actor() {
    "${HN_ACTOR_PYTHON:-python3}" -B policies/route_walk/export_actor.py policies/urdf_v1/policy_io.yaml \
        policies/urdf_v1/pretrained/hn_hyperv1_rough_lidar_model_4999.pt "$work/actor.npz"
}
