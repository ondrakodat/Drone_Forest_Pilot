#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/jazzy/setup.bash
workspace=$(mktemp -d)
trap 'rm -rf -- "$workspace"' EXIT
cp -a /workspace/src /workspace/colcon_defaults.yaml "$workspace/"
cd "$workspace"
colcon build --parallel-workers 2 --event-handlers console_direct+
source install/local_setup.bash
ros2 interface show forestpilot_interfaces/msg/ExplorationTarget
ros2 interface show forestpilot_interfaces/msg/SafetyStatus
colcon test --parallel-workers 2 --event-handlers console_direct+
colcon test-result --verbose
