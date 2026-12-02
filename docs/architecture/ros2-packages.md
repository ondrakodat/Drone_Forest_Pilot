# ROS 2 packages

This diagram includes planned packages. An arrow points from a dependent
package to one of its dependencies. Standard ROS middleware and message
packages are omitted from the diagram.

```mermaid
flowchart TD
    bringup[forestpilot_bringup] --> simulation[forestpilot_simulation]
    bringup --> px4[forestpilot_px4]
    bringup --> sensors[forestpilot_sensors]
    bringup --> localization[forestpilot_localization]
    bringup --> mapping[forestpilot_mapping]
    bringup --> exploration[forestpilot_exploration]
    bringup --> planning[forestpilot_planning]
    bringup --> safety[forestpilot_safety]
    sensors --> health[forestpilot_health]
    localization --> health
    safety --> health
    health --> interfaces[forestpilot_interfaces]
    mapping --> health
    planning --> health
    mapping --> interfaces
    mapping --> mapping_transport[forestpilot_mapping_transport]
    mapping_transport --> interfaces
    exploration --> interfaces
    exploration --> health
    exploration --> mapping
    planning --> interfaces
    planning --> mapping
    safety --> interfaces
    safety --> mapping
    safety --> planning
    px4 --> interfaces
    px4 --> health
    px4 --> px4_msgs
    simulation --> ros_gz_bridge
```

| Package | Owns |
| --- | --- |
| `forestpilot_interfaces` | Shared schemas where standard ROS types lack required semantics. |
| `forestpilot_health` | Shared timestamp validation and monotonic watchdogs for input monitoring. |
| `forestpilot_bringup` | Launch composition, profile selection and parameter validation. |
| `forestpilot_simulation` | Gazebo resources, bridges and simulation launch. |
| `forestpilot_px4` | PX4 telemetry, frame and timestamp translation, and vehicle command boundary. |
| `forestpilot_sensors` | Measurement validation, freshness and normalized sensor streams. |
| `forestpilot_localization` | Pose, odometry and transform validity. |
| `forestpilot_mapping` | Occupancy representation, integration and map revision. |
| `forestpilot_mapping_transport` | Native ROS serialization of occupancy, markers and the horizontal slice. |
| `forestpilot_exploration` | Frontier detection, goal selection and mission progression. |
| `forestpilot_planning` | Global path search, trajectory generation and candidate diagnostics. |
| `forestpilot_safety` | Independent health monitoring, trajectory checks and execution permission. |

Use the `forestpilot_*` package prefix and relative topic names so bringup can
namespace an instance. Put shared message generation in an `ament_cmake`
package. Python nodes can use `ament_python` and native nodes `ament_cmake`.
The PX4 package uses `ament_cmake_python` alongside C++ to install its
Python telemetry node with the C++ Offboard adapter. The Python mapping
package builds its native voxel integration module with setuptools. The
mapping transport uses CMake to link the generated ROS message types.
Keep node configuration in profile-scoped ROS parameter files, validate
required parameters at startup, and log changes in health and mission state
with the node's logger. Throttle repeated warnings from persistent faults.

See the [shared message definitions](ros2-interfaces.md).
