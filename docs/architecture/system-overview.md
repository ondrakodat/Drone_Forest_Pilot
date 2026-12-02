# System overview

ForestPilot navigates unfamiliar 3D environments using local observations.
The forest and warehouse simulations use a quadcopter and ground-truth
odometry. Each environment supplies the same ROS 2 observation, localization
and map contracts. Sensor coverage, pose quality and free clearance determine
where the system can propose motion.

| Layer | Responsibility |
| --- | --- |
| Adapters | Convert Gazebo sensor data and PX4 telemetry into ROS conventions. |
| Perception and localization | Validate samples, associate data with acquisition times and report pose validity. |
| Mapping | Update bounded 3D occupancy from valid sensor observations. |
| Mission goals | Rank reachable frontiers for exploration or approach a selected target track through observed free space. |
| Planning | Find a path and produce a time-parameterized candidate trajectory subject to clearance and motion limits. |
| Safety | Evaluate health and candidate motion independently and grant short-lived permission to execute. |
| Vehicle | Enforce permission at the command boundary. PX4 controls the flight response and retains its own failsafes. |
| Visualization | Observe diagnostics, sensor data and navigation outputs in RViz2. |

Phase 0 defines the architecture. Package boundaries, message types and safety
conditions in these documents describe the intended implementation. The
[package graph](ros2-packages.md) describes build-time dependencies and the
[data flow](data-flow.md) describes runtime inputs and outputs.
