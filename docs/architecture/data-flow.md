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
| `sensors/points` | `sensor_msgs/msg/PointCloud2` | Use XYZ in metres and the sensor frame. Validate layout and remove invalid points before integration. |
| `sensors/imu` | `sensor_msgs/msg/Imu` | Use SI units and explicit frame and covariance semantics. |
| `localization/odometry` | `nav_msgs/msg/Odometry` | Pose in the parent frame and twist in the child frame, with source validity reported separately. |
| `diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | Report missing, invalid and stale samples with component identity. Consumer timeouts independently detect silent publishers. |

Publish high-rate measurements with sensor-data QoS and configure matching
subscriptions. Validate bounded sample age, monotonicity within a stream and
measurement-to-pose timestamp alignment. Reject observations when a required
transform is unavailable at the sample time. Map integration uses the
sensor origin and observations from the same time and transform chain.

## Mapping and planning interfaces

Mapping exposes an occupancy snapshot with explicit bounds, resolution, frame,
timestamp and revision. The wire encoding will be chosen when the first mapping
package is implemented. An exploration goal uses a stamped pose in the map
frame. The global plan uses `nav_msgs/msg/Path` for the geometric route. The
local trajectory carries timed motion states, including the candidate identity,
its occupancy revision and motion constraints. A geometric path is for
inspection and planning. Only a permitted time-parameterized trajectory can
reach the vehicle command boundary.

## Vehicle interface

The adapter exposes normalized odometry and semantic vehicle status to the
core, including connection, control mode, armed state and battery availability.
Use `sensor_msgs/msg/BatteryState` when valid battery telemetry is available.
Represent unavailable fields explicitly. Keep PX4 message definitions,
offboard control and protocol time conversions inside the adapter.

The command boundary consumes a candidate trajectory and a short-lived
permission scoped to its exact identity and map revision. Stop requests are
delivered independently of the planning loop. The adapter reports whether the
requested transition was accepted, timed out or failed, and reports the
observed vehicle mode when available. See the [safety contract](safety-architecture.md)
for veto and expiry behavior.
