#!/usr/bin/env bash
set -eo pipefail

source /etc/os-release
test "${ID}:${VERSION_ID}" = "ubuntu:24.04"
printf 'OS %s\n' "$PRETTY_NAME"
source /opt/ros/jazzy/setup.bash
test "$ROS_DISTRO" = jazzy
printf 'ROS_DISTRO=%s\n' "$ROS_DISTRO"
python3 --version
cmake --version
c++ --version
dpkg-query -W python3-colcon-core ros-jazzy-ros2cli ros-jazzy-rmw-fastrtps-cpp

# Test a real generated C++ node in a disposable workspace.
workspace=$(mktemp -d)
trap 'rm -rf -- "$workspace"' EXIT
cd "$workspace"
ros2 pkg create --destination-directory src --build-type ament_cmake \
    --license MIT --node-name phase0_node forestpilot_environment_probe
colcon build --packages-select forestpilot_environment_probe
source install/local_setup.bash
ros2 run forestpilot_environment_probe phase0_node

# Separate ROS processes must exchange a message over the Jazzy Fast DDS RMW.
# timeout also bounds the lifetime of the background publisher on failure.
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
timeout 20s ros2 run demo_nodes_cpp talker >talker.log 2>&1 &
talker_pid=$!
if ! timeout 15s ros2 topic echo --once /chatter std_msgs/msg/String >listener.log 2>&1 ||
    ! grep -m 1 -E "^data: '?Hello World: [0-9]+'?$" listener.log; then
    cat talker.log >&2
    cat listener.log >&2
    exit 1
fi
kill "$talker_pid" 2>/dev/null || true
wait "$talker_pid" 2>/dev/null || true
printf 'PASS: Ubuntu, ROS 2 Jazzy, colcon build and ROS 2 communication\n'
