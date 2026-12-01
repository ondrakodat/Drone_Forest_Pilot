# System overview

ForestPilot will explore unknown 3D forest environments in simulation. The
first integrated milestone uses a simulated quadcopter and ground-truth
odometry. The core receives observations and state through ROS 2 interfaces,
without loading simulator or autopilot libraries.

| Layer | Responsibility |
| --- | --- |
| Adapters | Convert Gazebo sensor data and PX4 telemetry into ROS conventions. |
| Perception and localization | Validate samples, associate data with acquisition times and report pose validity. |
| Mapping | Update bounded 3D occupancy from valid sensor observations. |
| Exploration | Rank reachable frontiers and propose a target in observed free space. |
| Planning | Find a path and produce a time-parameterized candidate trajectory subject to clearance and motion limits. |
| Safety | Evaluate health and candidate motion independently and grant short-lived permission to execute. |
| Vehicle | Enforce permission at the command boundary. PX4 controls the flight response and retains its own failsafes. |
| Visualization | Observe diagnostics, sensor data and navigation outputs in RViz2. |

Phase 0 defines the architecture. Package boundaries, message types and safety
conditions in these documents describe the intended implementation. The
[package graph](ros2-packages.md) describes build-time dependencies and the
[data flow](data-flow.md) describes runtime inputs and outputs.
