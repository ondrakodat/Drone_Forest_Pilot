# ROS 2 interface definitions

These shared messages are generated from the
[forestpilot_interfaces package](../../ros2_ws/src/forestpilot_interfaces).
Set the ROS clock and frame for each stamped message according to the
[coordinate conventions](coordinate-systems.md).

| Message | Purpose |
| --- | --- |
| `ExplorationTarget` | Stamped goal pose with a target ID and occupancy-map revision. |
| `ExplorationFeedback` | Fresh start, arrival or blocked report for the active exploration target and map revision. |
| `InputStatus` | Machine-readable sensor or localization health and the latest valid acquisition stamp. |
| `MissionStatus` | Exploration state and active target ID. |
| `NavigationStatus` | Planning or execution state with the corresponding trajectory and map revision. |
| `NavigationPermission` | Short-lived positive lease or explicit denial tied to the exact trajectory and map revision. |
| `TrackedTarget` | Position of an explicitly selected target with a stable numeric identity, acquisition stamp, frame and validity. |
| `SafetyStatus` | Safety supervisor state and input-health details. |
| `SafetyEvent` | State or fault transition emitted on `safety/events`. |
| `SafeResponseRequest` | Bounded semantic Hold or Land request, repeated with a stable identity and deadline. |
| `VehicleState` | Adapter connection, armed state, mode and failsafe state without PX4-specific types. |
| `OccupancyGrid3D` | Bounded, revisioned set of observed voxels in a stamped map frame. |
| `TrajectoryCandidate` | Candidate identity, map revision and ordered time-indexed motion states. |
| `CheckClearance` | Request for independent swept-volume validation, with the candidate ID, map revision and check time in the result. |

Status values default to missing, inactive or unknown. Input-health reports
expire at their consumer. A healthy status describes prerequisites only.
Execution requires permission tied to the exact candidate trajectory and
map revision, as described in the [safety design](safety-architecture.md).
Publish acquisitions as standard ROS sensor and odometry messages. Use
`nav_msgs/msg/Path` for the global route and standard ROS diagnostics for
human-readable health reports.
