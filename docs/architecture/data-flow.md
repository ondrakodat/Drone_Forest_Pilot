# Data flow and interfaces

```mermaid
flowchart LR
    sensor[Sensor adapter] --> perception[Sensor validation]
    pose[Odometry source] --> localization[Localization validation]
    perception --> mapping[Occupancy mapping]
    localization --> mapping
    mapping --> exploration[Exploration]
    localization --> exploration
    exploration --> planner[Planning]
    mapping --> planner
    localization --> planner
    planner -->|candidate trajectory| safety[Safety supervisor]
    perception -->|health| safety
    localization -->|health| safety
    mapping -->|map and revision| safety
    adapter[PX4 adapter] -->|vehicle telemetry| safety
    safety -->|scoped permission or stop request| adapter
    planner -->|candidate trajectory| adapter
    adapter -->|approved execution| autopilot[PX4]
    autopilot -->|telemetry| adapter
```

## Sensor and localization interfaces

Names and types are initial contracts. Topic names are relative to the
ForestPilot instance namespace.

| Data | ROS type | Contract |
| --- | --- | --- |
| `sensors/rgb/image` | `sensor_msgs/msg/Image` | RGB and depth can arrive separately. Preserve the acquisition stamp and optical frame. |
| `sensors/depth/image` | `sensor_msgs/msg/Image` | Normalize depth to `32FC1` in metres. Treat non-finite, non-positive and out-of-range values as invalid. |
| `sensors/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | Intrinsics and dimensions must match the depth stream and its optical frame. |
| `sensors/depth/points` | `sensor_msgs/msg/PointCloud2` | Compact XYZ in the depth optical frame, with the original depth acquisition stamp. |
| `sensors/points` | `sensor_msgs/msg/PointCloud2` | Finite filtered LiDAR XYZ in the configured common frame with the original acquisition stamp. |
| `sensors/imu` | `sensor_msgs/msg/Imu` | Use SI units and explicit frame and covariance semantics. |
| `localization/odometry` | `nav_msgs/msg/Odometry` | Pose in the parent frame and twist in the child frame, with source validity reported separately. |
| `localization/pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | Accepted position, unit quaternion and pose covariance at the original odometry stamp. |
| `diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Report missing, invalid and stale samples with component identity. Consumer timeouts independently detect silent publishers. |

Publish high-rate measurements with sensor-data QoS and configure matching
subscriptions. Validate bounded sample age, monotonicity within a stream and
measurement-to-pose timestamp alignment. Reject observations when a required
transform is unavailable at the sample time. Map integration uses the
sensor origin and observations from the same time and transform chain.

The core validates `input/imu` and `input/odometry` and relays accepted
samples as `sensors/imu` and `localization/odometry`. The localization monitor
publishes `localization/pose` and can publish the corresponding dynamic
`odom → base_link` transform. Pose, odometry and TF use the source stamp and
the same normalized quaternion. The relays publish `health/imu` and
`health/localization` using `InputStatus`. The monitor supports one
replaceable odometry provider selected using `odometry_topic`.
[Provider interface and TF ownership](../decisions/ADR-004-localization-sources.md)

The safety supervisor checks both report freshness and acquisition age.
In minimal bringup, `safety/status` reports whether the configured inputs
are healthy. Forest bringup also evaluates the map, planner, trajectory,
odometry, vehicle state, link and optional battery.
Candidate admission requires the separate clearance and permission checks.

The camera processor consumes `input/camera/rgb/image_raw`,
`input/camera/depth/image_raw` and `input/camera/depth/camera_info`. It
publishes `rgb8` and little-endian `32FC1` in metres with the input stamp.
It accepts depth in metres (`32FC1`) or millimetres (`16UC1`). Each depth
image requires full-frame rectified intrinsics with the same acquisition
stamp and configured input frame. Non-finite and out-of-range pixels become
`NaN` in the normalized image and contribute no XYZ points. An all-invalid
frame produces an invalid health report. The output cloud uses a configurable
pixel stride. [ROS depth image convention](https://github.com/ros-infrastructure/rep/blob/master/rep-0118.rst) · [ROS CameraInfo contract](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/CameraInfo.msg)

`health/rgb` and `health/depth` report missing, invalid and stale data from
the camera processor. The steady clock expires valid inputs even when
simulated time stops. A ROS time jump backwards clears unmatched depth
frames and calibration messages.

The LiDAR processor consumes `input/lidar/points` with scalar floating-point
XYZ fields. Organized clouds may include point and row padding and either
byte order. It drops non-finite returns, filters radial distance in the
sensor frame, and keeps every `point_stride`-th surviving point. Then it
looks up TF2 at the nonzero acquisition stamp and publishes compact XYZ
in `target_frame`. The default range is `[0.2, 20.0)` metres and the default
target is `base_link`. `health/lidar` reports malformed, empty, untransformable
or expired scans. A backwards ROS time jump clears cached dynamic transforms.
[ROS PointCloud2 contract](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/PointCloud2.msg)

Enable both processors with `perception:=true` in the core launch. The forest
Compose stack enables them by default. Camera and LiDAR watchdogs publish
separate health topics. `required_inputs` in the safety profile determines
which streams gate the supervisor.

### Camera and LiDAR timing with IMU

The camera, LiDAR and normalized IMU preserve acquisition time in the same
ROS clock domain. RGB, depth and LiDAR run at independent rates. Future
fusion can use a normalized IMU sample with the same stamp or interpolate
between the nearest measurements on both sides within a configured time
window. The forest check exercises a 50 ms window on each side and verifies
the sensor-to-IMU transforms. Interpolation and state estimation belong to
the localization pipeline.

Future mapping can use the configured `lidar_frame` and the cloud stamp to
recover the LiDAR origin in the mapping frame. `sensors/points` coordinates
express the returns in `target_frame`. Use the source optical frame and stamp
for depth points. Discard out-of-order and pre-reset observations before
consuming them in a fusion or mapping buffer.

## Mapping and planning interfaces

The optional `path_planner` uses `mapping/occupancy`, `exploration/target`,
`localization/odometry` and `health/localization`. It publishes the global
route on `planning/global_path`, a timed local proposal on
`planning/candidate` and the outcome on `planning/status` and
`planning/diagnostics`. A zero trajectory ID and empty samples withdraw a
proposal. Candidate identity and occupancy revision are the join keys for
the independent clearance check. [Planning decision](../decisions/ADR-007-path-planning.md)

The occupancy mapper consumes `sensors/depth/points` and
`health/localization`. It integrates a fresh optical cloud only when the
localization report is valid and TF2 resolves the camera in the map frame
at the acquisition stamp. A bounded queue allows for small arrival-order
differences. The mapper drops pending observations when localization loses
validity and clears the map on a backwards ROS clock jump.

| Topic | ROS type | Contract |
| --- | --- | --- |
| `mapping/occupancy` | `forestpilot_interfaces/msg/OccupancyGrid3D` | Coherent snapshot with origin, dimensions, resolution, frame, stamp and revision. Absent in-bounds cells are unknown. |
| `mapping/markers` | `visualization_msgs/msg/MarkerArray` | Occupied and free voxel centres plus the map bounds. |
| `mapping/slice` | `nav_msgs/msg/OccupancyGrid` | Horizontal slice with unknown `-1`, free `0` and occupied `100`. |
| `mapping/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Per-update point and voxel counts, dictionary table bytes and measured processing times. |

The snapshot, markers and slice use reliable transient-local QoS. During
an input outage their last update keeps its original stamp. A reset
publishes an empty snapshot with a new revision to invalidate prior cells.
[Occupancy update rules](../decisions/ADR-003-mapping-approach.md)

The exploration node groups free-to-unknown boundaries and publishes an
envelope-safe observation pose on `exploration/target`. The preview path is
published on `exploration/preview_path`, with markers on `exploration/frontiers`.
`exploration/status` carries mission state, and `exploration/summary` records
terminal statistics. A zero target ID withdraws the goal. The active target
and any matching feedback are scoped to the current map revision.
[Frontier selection and lifecycle](../decisions/ADR-006-frontier-observation-poses.md)

The global plan uses `nav_msgs/msg/Path` for the geometric route. A
`TrajectoryCandidate` carries a candidate identity, occupancy revision,
expiry and time-indexed poses, velocities and accelerations. The
`CheckClearance` contract requests swept-volume checks. The planning package
validates candidate structure and timing. `safety/check_clearance` checks the
straight segments joining the samples against occupied, unknown and exterior
space in the specified current map revision. Each response records its check
time and publishes the reason on `safety/clearance/diagnostics`.
[Sweep and freshness rules](../decisions/ADR-005-swept-voxel-clearance.md)

## Vehicle interface

The adapter exposes normalized odometry and semantic vehicle status to the
core, including connection, control mode, armed state and battery availability.
Use `sensor_msgs/msg/BatteryState` when valid battery telemetry is available.
Represent unavailable fields explicitly. Keep PX4 message definitions,
offboard control and protocol time conversions inside the adapter.

The PX4 adapter publishes `vehicle/state` from the versioned
`/fmu/out/vehicle_status_v4` topic using best-effort QoS. It uses the PX4
timestamp to reject duplicate reports and a monotonic timer to expire
telemetry. The normalized header records the local ROS report time.
The `connected` field indicates recent valid status from that topic.
The adapter also normalizes `/fmu/out/battery_status_v1` to
`vehicle/battery`. An unavailable charge estimate is reported as NaN.

The opt-in SITL command adapter reads PX4 local position and land detection.
It aligns the ROS and PX4 local frames, pairs trajectories with fresh
permission and uses the paired `/fmu/vehicle_command` service. When PX4
confirms Offboard mode, it sends a position heartbeat and time-sampled
setpoints in local NED. The telemetry-only profile is the default.

- [PX4 message versioning](https://docs.px4.io/v1.18/en/ros2/px4_ros2_msg_translation_node#in-ros-applications)
- [PX4 DDS topic definitions](https://docs.px4.io/v1.18/en/middleware/dds_topics)

The safety supervisor publishes a short-lived permission scoped to the
candidate identity and map revision. It requests a safe mode independently
of the planning loop. The SITL adapter publishes the command result and
observed mode on `vehicle/offboard/diagnostics`.
[Safety contract](safety-architecture.md) · [SITL Offboard decision](../decisions/ADR-009-sitl-offboard.md)
