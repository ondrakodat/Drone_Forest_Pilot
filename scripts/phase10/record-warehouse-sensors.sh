#!/usr/bin/env bash
set -euo pipefail

if [[ ${FOREST_SCENARIO:-} != warehouse || ${FORESTPILOT_MAPPING_LIDAR:-} != 1 ||
      ${FORESTPILOT_LIDAR_SCAN:-} != panoramic-upper || ${FORESTPILOT_SITL_OFFBOARD:-0} != 0 ||
      ${ROS_AUTOMATIC_DISCOVERY_RANGE:-} != LOCALHOST ]]; then
    echo "Run inside the isolated warehouse Compose service with upper panoramic LiDAR mapping." >&2
    exit 1
fi

output=${1:?Specify a new ROS bag directory}
if [[ -e $output ]]; then
    echo "The bag directory already exists: $output" >&2
    exit 1
fi

env --default-signal=INT,TERM timeout --signal INT --kill-after=5s 150s \
    ros2 bag record --use-sim-time --disable-keyboard-controls --output "$output" --topics \
    /clock /tf_static /forestpilot/input/imu /forestpilot/input/odometry \
    /forestpilot/input/camera/depth/image_raw /forestpilot/input/camera/depth/camera_info \
    /forestpilot/input/lidar/points /forestpilot/vehicle/state /forestpilot/vehicle/battery &
recorder=$!
stop_recording() {
    kill -INT "$recorder" 2>/dev/null || true
    # ros2 bag may return its interrupt status after closing the bag normally.
    wait "$recorder" || [[ $? == 2 || $? == 130 ]]
}
trap 'stop_recording || true' EXIT
bash /control-checks/sitl-control-check.sh live-envelope
trap - EXIT
stop_recording
test -s "$output/metadata.yaml"
