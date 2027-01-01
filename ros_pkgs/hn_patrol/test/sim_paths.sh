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
