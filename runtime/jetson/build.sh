#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Build on the intended CPU. No device probing, installation or service registration.
set -eo pipefail
if [[ $# != 1 || -e $1 || -L $1 ]]; then
    echo "Usage: bash runtime/jetson/build.sh NEW_WORKSPACE" >&2
    exit 2
fi
root=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)
revision=44c6847207db06d232d8eee19bccab473123f815
mkdir "$1"
cd "$1"
export PYTHONDONTWRITEBYTECODE=1 CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-3}
git -C "$root" archive "$revision" ros_pkgs/hn_interfaces | tar -x
source /opt/ros/jazzy/setup.bash
source "$root/tools/fastdds_sim.sh"
export ROS_HOME="$PWD/ros-home" ROS_LOG_DIR="$PWD/ros-log"
packages=(ros_pkgs/hn_interfaces "$root/ros_pkgs/hn_sim_interfaces" "$root/ros_pkgs/hn_device_protocol"
          "$root/ros_pkgs/hn_device")
colcon build --base-paths "${packages[@]}" --merge-install --cmake-args \
    --no-warn-unused-cli -DHN_BENCH_ONLY=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/local_setup.bash
colcon test --base-paths "${packages[@]}" --merge-install --packages-select hn_device_protocol hn_device \
    --return-code-on-test-failure
colcon test-result --verbose
nm -C install/lib/hn_device/bench_observer > observer.symbols
grep -q 'hn_device::Bench::ingest' observer.symbols
grep -q ' [Tt] hn_decode$' observer.symbols
if grep -E ' (hn_encode|hn_apply|hn_receive|hn_board_arm|hn_uart_start|hn_motor_encode)$|hn_device_protocol::encode_command\(|hn_device::(pack|valid_targets|valid_motion)\(' observer.symbols; then
    echo "Command path linked in passive observer" >&2
    exit 1
fi
test "$(ls -A install/lib/hn_device)" = bench_observer
# Publish only after the tests and symbol checks have succeeded.
(cd install/lib && sha256sum hn_device/bench_observer \
    libhn_{interfaces,sim_interfaces}__rosidl_{generator_c,typesupport_cpp,typesupport_fastrtps_cpp,typesupport_introspection_cpp}.so) > verified.sha256
