#!/usr/bin/env bash
set -euo pipefail

if [[ ${FOREST_SCENARIO:-} != open || ${GZ_IP:-} != 127.0.0.1 ||
      ${ROS_AUTOMATIC_DISCOVERY_RANGE:-} != LOCALHOST || ${FORESTPILOT_SITL_OFFBOARD:-0} != 0 ]]; then
    echo "Run inside the isolated open-forest Compose service with normal Offboard disabled." >&2
    exit 1
fi

export FORESTPILOT_SITL_OFFBOARD=1
logs=$(mktemp -d)
pids=()

cleanup() {
    kill "${pids[@]}" 2>/dev/null || true
    wait "${pids[@]}" 2>/dev/null || true
    rm -f "$logs/safety.log" "$logs/clearance.log" "$logs/offboard.log"
    rmdir "$logs"
}
trap cleanup EXIT

safety="$(ros2 pkg prefix forestpilot_safety)/lib/forestpilot_safety"
adapter="$(ros2 pkg prefix forestpilot_px4)/lib/forestpilot_px4"
shared=(--ros-args -r __ns:=/forestpilot/verification -p use_sim_time:=true)
odometry=(-r localization/odometry:=/forestpilot/localization/odometry)

"$safety/safety_supervisor" "${shared[@]}" "${odometry[@]}" \
    -r health/imu:=/forestpilot/health/imu \
    -r health/localization:=/forestpilot/health/localization -r vehicle/state:=/forestpilot/vehicle/state \
    -r vehicle/battery:=/forestpilot/vehicle/battery -p enforce_navigation:=true \
    -p 'required_inputs:=[localization]' -p 'navigation_inputs:=[imu]' \
    -p max_candidate_age_sec:=20.0 -p max_map_age_sec:=20.0 -p max_battery_age_sec:=10.0 \
    -p response_timeout_sec:=4.0 \
    >"$logs/safety.log" 2>&1 &
pids+=("$!")
"$safety/clearance_server" "${shared[@]}" -p max_map_age_sec:=20.0 >"$logs/clearance.log" 2>&1 &
pids+=("$!")
"$adapter/px4_sitl_offboard" "${shared[@]}" "${odometry[@]}" >"$logs/offboard.log" 2>&1 &
offboard=$!
pids+=("$offboard")

if ! python3 /control-checks/check-control.py "${1:-motion}" --offboard-pid "$offboard"; then
    tail -n 40 "$logs/safety.log" "$logs/clearance.log" "$logs/offboard.log"
    exit 1
fi
