#!/usr/bin/env bash
set -euo pipefail

check=${1:-motion}
scenario=${FOREST_SCENARIO:-}
expected_scenario=open
case "$check" in
    live-*) expected_scenario=warehouse ;;
    course-speed) expected_scenario=speed_track ;;
    course-*) expected_scenario=flight_course ;;
    forest-slalom) expected_scenario=forest_slalom ;;
    forest-switchback) expected_scenario=forest_switchback ;;
esac
if [[ $scenario != "$expected_scenario" && ( $check == course-* || $check == forest-* || $scenario != open ) ]] ||
   [[ ${GZ_IP:-} != 127.0.0.1 ||
      ${ROS_AUTOMATIC_DISCOVERY_RANGE:-} != LOCALHOST || ${FORESTPILOT_SITL_OFFBOARD:-0} != 0 ]]; then
    echo "Run inside the isolated Compose service with normal Offboard disabled and the required scenario." >&2
    exit 1
fi
if [[ $check == live-obstacle && ( $scenario != warehouse || ${FORESTPILOT_MAPPING_LIDAR:-0} != 1 ||
      ${FORESTPILOT_LIDAR_SCAN:-forward} != panoramic-upper ) ]]; then
    echo "The obstacle probe requires the warehouse with upper panoramic LiDAR mapping." >&2
    exit 1
fi

export FORESTPILOT_SITL_OFFBOARD=1
logs=$(mktemp -d)
pids=()

cleanup() {
    kill "${pids[@]}" 2>/dev/null || true
    wait "${pids[@]}" 2>/dev/null || true
    rm -f "$logs/safety.log" "$logs/clearance.log" "$logs/offboard.log" "$logs/follow.log" "$logs/planner.log" "$logs/explorer.log" "$logs/spawn.log"
    rmdir "$logs"
}
trap cleanup EXIT

safety="$(ros2 pkg prefix forestpilot_safety)/lib/forestpilot_safety"
adapter="$(ros2 pkg prefix forestpilot_px4)/lib/forestpilot_px4"
shared=(--ros-args -r __ns:=/forestpilot/verification -p use_sim_time:=true)
odometry=(-r localization/odometry:=/forestpilot/localization/odometry)
handoff=false
revalidate=false
report_period=0.1
fixture_age=20.0
battery_age=10.0
clearance_remap=()
command_remap=()
map_remap=()
velocity_feedforward=false
acceleration_feedforward=false
navigation_inputs='[imu]'
frontier_check=false
if [[ $check == live-explore || $check == live-obstacle ]]; then
    frontier_check=true
fi
if [[ $check == handoff || $check == pending-map || $check == planner-* || $check == course-chain ||
      $frontier_check == true ]]; then
    handoff=true
fi
if [[ $check == pending-map || $check == priming-map || $check == pending-offboard-map ||
      $check == lost-offboard-reply || $check == offboard-ack-timeout || $check == planner-* ]]; then
    fixture_age=30.0
fi
if [[ $check == planner-revalidate || $check == pending-map || $check == priming-map ||
      $check == pending-offboard-map || $check == lost-offboard-reply || $check == offboard-ack-timeout ||
      $frontier_check == true ]]; then
    revalidate=true
    report_period=0.05
fi
if [[ $check == course-* || $check == forest-* ]]; then
    report_period=0.05
fi
if [[ $check == pending-map ]]; then
    clearance_remap=(-r safety/check_clearance:=safety/check_clearance_impl)
    battery_age=$fixture_age
fi
if [[ $check == pending-offboard-map || $check == lost-offboard-reply || $check == offboard-ack-timeout ]]; then
    command_remap=(-r /fmu/vehicle_command:=/forestpilot/verification/vehicle/command_proxy)
fi
if [[ $check == live-* ]]; then
    map_remap=(-r mapping/occupancy:=/forestpilot/mapping/occupancy)
    fixture_age=1.0
    navigation_inputs='[imu,depth]'
fi
candidate_age=$fixture_age
if [[ $frontier_check == true ]]; then
    candidate_age=30.0
fi
motion_limits=()
tracking_limits=()
if [[ $check == course-speed ]]; then
    fixture_age=35.0
    candidate_age=35.0
    acceleration_feedforward=true
    velocity_feedforward=true
    motion_limits=(-p horizon_m:=105.0 -p max_speed_mps:=9.0 -p max_acceleration_mps2:=2.0
                   -p max_start_error_m:=1.4 -p max_start_velocity_error_mps:=1.0 -p safety_margin_m:=1.1)
    tracking_limits=(-p world_enu:=true -p max_setpoint_error_m:=1.4 -p max_alignment_error_m:=1.4)
elif [[ $check == forest-* ]]; then
    velocity_feedforward=true
fi

"$safety/safety_supervisor" "${shared[@]}" "${odometry[@]}" "${map_remap[@]}" \
    "${motion_limits[@]}" \
    -r health/imu:=/forestpilot/health/imu \
    -r health/depth:=/forestpilot/health/depth \
    -r health/localization:=/forestpilot/health/localization -r vehicle/state:=/forestpilot/vehicle/state \
    -r vehicle/battery:=/forestpilot/vehicle/battery -p enforce_navigation:=true \
    -p 'required_inputs:=[localization]' -p "navigation_inputs:=$navigation_inputs" \
    -p "max_candidate_age_sec:=$candidate_age" -p "max_map_age_sec:=$fixture_age" -p "max_battery_age_sec:=$battery_age" \
    -p response_timeout_sec:=4.0 -p "allow_handoff:=$handoff" \
    -p "allow_map_revalidation:=$revalidate" -p "report_period_sec:=$report_period" \
    -p "trace_map_revalidation:=${FORESTPILOT_TRACE_REVALIDATION:-false}" \
    >"$logs/safety.log" 2>&1 &
pids+=("$!")
"$safety/clearance_server" "${shared[@]}" "${clearance_remap[@]}" "${map_remap[@]}" \
    -p "max_map_age_sec:=$fixture_age" >"$logs/clearance.log" 2>&1 &
pids+=("$!")
"$adapter/px4_sitl_offboard" "${shared[@]}" "${odometry[@]}" "${command_remap[@]}" -p "allow_handoff:=$handoff" \
    "${tracking_limits[@]}" \
    -p "acceleration_feedforward:=$acceleration_feedforward" \
    -p "allow_map_revalidation:=$revalidate" -p "velocity_feedforward:=$velocity_feedforward" \
    -p "trace_inhibition:=${FORESTPILOT_TRACE_REVALIDATION:-false}" >"$logs/offboard.log" 2>&1 &
offboard=$!
pids+=("$offboard")

if [[ $check == follow ]]; then
    follow_graph=(--ros-args -r __ns:=/forestpilot/follow_check -p use_sim_time:=true)
    exploration="$(ros2 pkg prefix forestpilot_exploration)/lib/forestpilot_exploration"
    planning="$(ros2 pkg prefix forestpilot_planning)/lib/forestpilot_planning"
    "$exploration/target_follower" "${follow_graph[@]}" "${odometry[@]}" \
        -r health/localization:=/forestpilot/health/localization -p target_id:=7 \
        -p max_input_age_sec:=20.0 -p max_goal_step_m:=0.32 >"$logs/follow.log" 2>&1 &
    pids+=("$!")
    "$planning/path_planner" "${follow_graph[@]}" "${odometry[@]}" \
        -r health/localization:=/forestpilot/health/localization -r exploration/target:=follow/target \
        -p max_age_sec:=20.0 -p goal_max_age_sec:=0.35 -p allow_detour:=false >"$logs/planner.log" 2>&1 &
    pids+=("$!")
fi

if [[ $check == planner-* || $check == live-envelope ]]; then
    exploration="$(ros2 pkg prefix forestpilot_exploration)/lib/forestpilot_exploration"
    planning="$(ros2 pkg prefix forestpilot_planning)/lib/forestpilot_planning"
    localization=(-r health/localization:=/forestpilot/health/localization)
    "$exploration/target_follower" "${shared[@]}" "${odometry[@]}" "${localization[@]}" "${map_remap[@]}" \
        -p target_id:=7 -p "max_input_age_sec:=$fixture_age" -p max_goal_step_m:=0.30 >"$logs/follow.log" 2>&1 &
    pids+=("$!")
    "$planning/path_planner" "${shared[@]}" "${odometry[@]}" "${localization[@]}" "${map_remap[@]}" \
        -r exploration/target:=follow/target -r vehicle/state:=/forestpilot/vehicle/state \
        -p "max_age_sec:=$fixture_age" -p goal_max_age_sec:=0.35 -p allow_detour:=false -p "allow_handoff:=$handoff" \
        -p horizon_m:=0.30 -p handoff_settle_sec:=2.5 -p "allow_map_revalidation:=$revalidate" \
        -p "trace_map_revalidation:=${FORESTPILOT_TRACE_REVALIDATION:-false}" \
        >"$logs/planner.log" 2>&1 &
    pids+=("$!")
fi

if [[ $check == live-obstacle ]]; then
    ros2 run ros_gz_bridge parameter_bridge /world/forest_warehouse/create@ros_gz_interfaces/srv/SpawnEntity \
        --ros-args -r __node:=warehouse_obstacle_bridge >"$logs/spawn.log" 2>&1 &
    pids+=("$!")
fi

if [[ $frontier_check == true ]]; then
    exploration="$(ros2 pkg prefix forestpilot_exploration)/lib/forestpilot_exploration"
    planning="$(ros2 pkg prefix forestpilot_planning)/lib/forestpilot_planning"
    localization=(-r health/localization:=/forestpilot/health/localization)
    "$exploration/frontier_explorer" "${shared[@]}" "${localization[@]}" "${map_remap[@]}" \
        -r localization/pose:=/forestpilot/localization/pose \
        -p max_search_cells:=160 -p max_groups:=12 -p max_viewpoints:=12 -p max_visibility_cells:=16 \
        -p max_observation_distance_m:=0.60 \
        >"$logs/explorer.log" 2>&1 &
    pids+=("$!")
    "$planning/path_planner" "${shared[@]}" "${odometry[@]}" "${localization[@]}" "${map_remap[@]}" \
        -r vehicle/state:=/forestpilot/vehicle/state -p "max_age_sec:=$fixture_age" \
        -p horizon_m:=0.65 -p handoff_settle_sec:=2.5 -p "allow_handoff:=$handoff" \
        -p "allow_map_revalidation:=$revalidate" -p "trace_map_revalidation:=${FORESTPILOT_TRACE_REVALIDATION:-false}" \
        >"$logs/planner.log" 2>&1 &
    pids+=("$!")
fi

if ! PYTHONPATH="/simulation:${PYTHONPATH:-}" python3 /control-checks/check-control.py "$check" --offboard-pid "$offboard"; then
    tail -n 40 "$logs"/*.log
    exit 1
fi
