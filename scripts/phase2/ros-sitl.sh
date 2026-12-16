#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/jazzy/setup.bash
source /opt/forestpilot-px4/local_setup.bash
source /opt/forestpilot/install/local_setup.bash

if (($# > 0)); then
    exec "$@"
fi

state_bridge_config=$(mktemp --suffix=.yaml)
perception_bridge_config=$(mktemp --suffix=.yaml)
pids=()
cleanup() {
    kill "${pids[@]}" 2>/dev/null || true
    wait "${pids[@]}" 2>/dev/null || true
    rm -f "$state_bridge_config" "$perception_bridge_config"
}
trap cleanup EXIT
trap 'exit 0' TERM INT

world="/world/forest_${FOREST_SCENARIO}"
model="$world/model/x500_depth_0/link"
rgb="$model/camera_link/sensor/IMX214"
cat > "$state_bridge_config" <<EOF
- ros_topic_name: /clock
  gz_topic_name: $world/clock
  ros_type_name: rosgraph_msgs/msg/Clock
  gz_type_name: gz.msgs.Clock
  direction: GZ_TO_ROS
  qos_profile: CLOCK
- ros_topic_name: input/imu
  gz_topic_name: $model/base_link/sensor/imu_sensor/imu
  ros_type_name: sensor_msgs/msg/Imu
  gz_type_name: gz.msgs.IMU
  direction: GZ_TO_ROS
  qos_profile: SENSOR_DATA
  frame_id: imu_link
- ros_topic_name: input/odometry
  gz_topic_name: /model/x500_depth_0/odometry
  ros_type_name: nav_msgs/msg/Odometry
  gz_type_name: gz.msgs.Odometry
  direction: GZ_TO_ROS
  qos_profile: SENSOR_DATA
EOF
cat > "$perception_bridge_config" <<EOF
- ros_topic_name: input/camera/rgb/image_raw
  gz_topic_name: $rgb/image
  ros_type_name: sensor_msgs/msg/Image
  gz_type_name: gz.msgs.Image
  direction: GZ_TO_ROS
  qos_profile: SENSOR_DATA
  lazy: true
- ros_topic_name: input/camera/rgb/camera_info
  gz_topic_name: $rgb/camera_info
  ros_type_name: sensor_msgs/msg/CameraInfo
  gz_type_name: gz.msgs.CameraInfo
  direction: GZ_TO_ROS
  qos_profile: SENSOR_DATA
  lazy: true
- ros_topic_name: input/camera/depth/image_raw
  gz_topic_name: /depth_camera
  ros_type_name: sensor_msgs/msg/Image
  gz_type_name: gz.msgs.Image
  direction: GZ_TO_ROS
  qos_profile: SENSOR_DATA
  lazy: true
- ros_topic_name: input/camera/depth/camera_info
  gz_topic_name: /camera_info
  ros_type_name: sensor_msgs/msg/CameraInfo
  gz_type_name: gz.msgs.CameraInfo
  direction: GZ_TO_ROS
  qos_profile: SENSOR_DATA
  lazy: true
- ros_topic_name: input/lidar/points
  gz_topic_name: /forestpilot_sim/lidar/points
  ros_type_name: sensor_msgs/msg/PointCloud2
  gz_type_name: gz.msgs.PointCloudPacked
  direction: GZ_TO_ROS
  qos_profile: SENSOR_DATA
  frame_id: lidar_link
  lazy: true
EOF

/opt/forestpilot-xrce/bin/MicroXRCEAgent udp4 -p 8888 &
pids+=("$!")
ros2 run forestpilot_px4 px4_telemetry --ros-args -r __ns:=/forestpilot \
    -p use_sim_time:=true -p telemetry_timeout_sec:=4.0 &
pids+=("$!")
# Keep clock and odometry callbacks independent of image and cloud conversion.
ros2 run ros_gz_bridge parameter_bridge --ros-args -r __ns:=/forestpilot -r __node:=sitl_state_bridge \
    -p "config_file:=$state_bridge_config" &
pids+=("$!")
ros2 run ros_gz_bridge parameter_bridge --ros-args -r __ns:=/forestpilot -r __node:=sitl_perception_bridge \
    -p "config_file:=$perception_bridge_config" &
pids+=("$!")
# The simulated RGB and depth lenses share an origin in the upstream Oak-D Lite SDF.
ros2 run tf2_ros static_transform_publisher --frame-id base_link --child-frame-id oakd_optical_frame \
    --x 0.13233 --y 0 --z 0.26078 --qx -0.5 --qy 0.5 --qz -0.5 --qw 0.5 \
    --ros-args -r __node:=sim_camera_transform &
pids+=("$!")
ros2 run tf2_ros static_transform_publisher --frame-id base_link --child-frame-id lidar_link \
    --x 0.16 --y 0 --z 0.34 --ros-args -r __node:=sim_lidar_transform &
pids+=("$!")
ros2 run tf2_ros static_transform_publisher --frame-id base_link --child-frame-id imu_link \
    --ros-args -r __node:=sim_imu_transform &
pids+=("$!")
follow_id=${FORESTPILOT_FOLLOW_TARGET_ID:-0}
navigation=true
perception=true
mapping=true
prepared=false
case "$FOREST_SCENARIO" in
    flight_course|forest_slalom|forest_switchback|speed_track) prepared=true ;;
esac
if [[ $prepared == true ]]; then
    perception=false
    mapping=false
fi
if [[ ${FORESTPILOT_SITL_SENSOR_ONLY:-0} == 1 || $prepared == true ]]; then
    if [[ $follow_id != 0 || ${FORESTPILOT_SITL_OFFBOARD:-0} != 0 ]]; then
        echo "Sensor-only SITL requires follow and normal Offboard to be disabled." >&2
        exit 1
    fi
    navigation=false
fi
explore=$navigation
mapping_args=()
if [[ $follow_id != 0 ]]; then
    explore=false
fi
if [[ ${FORESTPILOT_MAPPING_LIDAR:-0} == 1 ]]; then
    mapping_args+=(mapping_lidar_frame:=lidar_link)
fi
if [[ -n ${FORESTPILOT_MAPPING_PERIOD_SEC:-} ]]; then
    mapping_args+=("mapping_update_period_sec:=$FORESTPILOT_MAPPING_PERIOD_SEC")
fi
ros2 launch forestpilot_bringup core.launch.py profile:=simulation "perception:=$perception" "mapping:=$mapping" \
    "clearance:=$navigation" "exploration:=$explore" "follow_target_id:=$follow_id" \
    "planning:=$navigation" "safety_navigation:=$navigation" \
    "${mapping_args[@]}" &
pids+=("$!")
if [[ ${FORESTPILOT_SITL_OFFBOARD:-0} == 1 ]]; then
    ros2 run forestpilot_px4 px4_sitl_offboard --ros-args -r __ns:=/forestpilot -p use_sim_time:=true &
    pids+=("$!")
fi

wait -n "${pids[@]}"
