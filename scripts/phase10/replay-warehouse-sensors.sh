#!/usr/bin/env bash
set -euo pipefail

bag=${1:?Specify the warehouse sensor bag directory}
if [[ ${ROS_AUTOMATIC_DISCOVERY_RANGE:-} != LOCALHOST ]]; then
    echo "Run the benchmark in an isolated ROS graph with localhost discovery." >&2
    exit 1
fi

pids=()
cleanup() {
    kill "${pids[@]}" 2>/dev/null || true
    wait "${pids[@]}" 2>/dev/null || true
}
trap cleanup EXIT

ros2 launch forestpilot_bringup core.launch.py profile:=simulation perception:=true mapping:=true \
    mapping_lidar_frame:=lidar_link mapping_update_period_sec:=0.63 clearance:=true exploration:=true \
    planning:=true safety_navigation:=true &
pids+=("$!")
python3 "$(dirname "$0")/check-sensor-replay.py" &
probe=$!
pids+=("$probe")
ros2 bag play "$bag" --rate 1.0 --delay 5 --disable-keyboard-controls
wait "$probe"
