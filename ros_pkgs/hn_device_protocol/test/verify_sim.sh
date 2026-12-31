#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# No node, DDS, socket or flash operation. All build products stay in a new directory.
set -eo pipefail
if [[ $# -gt 1 || ( $# -eq 1 && "$1" != "--physics" ) ]]; then
    echo "Usage: bash test/verify_sim.sh [--physics]" >&2
    exit 2
fi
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
if [[ ${1:-} == "--physics" ]]; then
    paths+=(policies/route_walk tools/map/synthetic_hfield_scene.py policies/urdf_v1 description/hn_v1_hyper)
fi
git -C "$root" archive "$revision" "${paths[@]}" | tar -x -C "$work"
cd "$work"

if command -v arm-none-eabi-gcc >/dev/null; then
    for unit in codec receiver mapping; do
        arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -std=c11 -Os -ffreestanding \
            -Wall -Wextra -Wpedantic -Werror -I"$root/firmware/hn_link/include" \
            -c "$root/firmware/hn_link/src/$unit.c" -o "$unit.o"
    done
    python3 -B "$root/tools/generate_hn_sim_limits.py" "$work/hn_sim_limits.h"
    arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -std=c11 -Os -ffreestanding \
        -Wall -Wextra -Wpedantic -Werror -I"$root/firmware/hn_link/include" \
        -I"$root/firmware/hn_control/include" -I"$work" \
        -c "$root/firmware/hn_control/src/hn_sim_guard.c" -o hn_sim_guard.o
    echo "Cortex-M4 compile passed (IF-12 and SIM guard objects only)"
else
    echo "SKIP Cortex-M4 compile (arm-none-eabi-gcc unavailable)"
fi

source /opt/ros/jazzy/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
colcon build --base-paths ros_pkgs/hn_interfaces "$pkg" --packages-up-to hn_device_protocol
source "$work/install/local_setup.bash"
colcon test --base-paths "$pkg" --packages-select hn_device_protocol --return-code-on-test-failure
colcon test-result --verbose

if [[ ${1:-} == "--physics" ]]; then
    export MUJOCO_GL=disable OPENBLAS_NUM_THREADS=1
    python3 -B tools/map/synthetic_hfield_scene.py --kind flat --out "$work/flat"
    "${HN_ACTOR_PYTHON:-python3}" -B policies/route_walk/export_actor.py policies/urdf_v1/policy_io.yaml \
        policies/urdf_v1/pretrained/hn_hyperv1_rough_lidar_model_4999.pt "$work/actor.npz"
    python3 -B "$pkg/test/physics_trace.py" --root "$work" --out "$work/trace.txt"
    "$work/build/hn_device_protocol/replay" "$work/trace.txt"
fi
