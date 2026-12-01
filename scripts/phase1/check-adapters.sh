#!/usr/bin/env bash
set -eo pipefail

export GZ_IP=127.0.0.1
ros2 launch forestpilot_simulation core_world.launch.py >gazebo.log 2>&1 &
gazebo_pid=$!
ros2 run forestpilot_px4 px4_telemetry --ros-args -r __ns:=/forestpilot >px4.log 2>&1 &
px4_pid=$!
cleanup() {
    kill "$gazebo_pid" "$px4_pid" 2>/dev/null || true
    wait "$gazebo_pid" "$px4_pid" 2>/dev/null || true
}
trap cleanup EXIT

if ! python3 /usr/local/bin/forestpilot-check-adapters.py; then
    cat gazebo.log px4.log core.log >&2
    exit 1
fi
