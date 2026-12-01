#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/jazzy/setup.bash
source /opt/forestpilot-px4/local_setup.bash
workspace=$(mktemp -d)
launch_pid=
cleanup() {
    if [[ -n "$launch_pid" ]]; then
        kill "$launch_pid" 2>/dev/null || true
        wait "$launch_pid" 2>/dev/null || true
    fi
    rm -rf -- "$workspace"
}
trap cleanup EXIT
cp -a /workspace/src /workspace/colcon_defaults.yaml "$workspace/"
cd "$workspace"
colcon build --parallel-workers 2
source install/local_setup.bash
ros2 interface show forestpilot_interfaces/msg/ExplorationTarget >/dev/null
ros2 interface show forestpilot_interfaces/msg/SafetyStatus >/dev/null
colcon test --parallel-workers 2
colcon test-result --verbose

export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch forestpilot_bringup core.launch.py >core.log 2>&1 &
launch_pid=$!
if ! python3 /usr/local/bin/forestpilot-check-core.py; then
    cat core.log >&2
    exit 1
fi
if ! timeout 15s ros2 topic echo --once /forestpilot/safety/status \
    forestpilot_interfaces/msg/SafetyStatus >cli.log 2>&1 ||
    ! grep -Fx 'inputs_healthy: false' cli.log; then
    cat cli.log core.log >&2
    exit 1
fi

bash /usr/local/bin/forestpilot-check-adapters
