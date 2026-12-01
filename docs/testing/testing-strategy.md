# Testing strategy

Run environment smoke checks first, then test algorithms, ROS integration
and full simulation separately. Record the command, versions, input seed
and result for each acceptance run.

| Layer | Tests and expected results |
| --- | --- |
| Phase 0 environment | Build a standalone ament package with colcon, pass a ROS 2 demo message across processes, start Gazebo and boot PX4 SITL. |
| Algorithm units | Repeat deterministic coordinate transformations, ray updates, frontier extraction, pathfinding and safety transition tests. Explicitly exercise unknown space, map bounds, invalid depth and inadequate clearance. |
| ROS integration | Validate message and transform timing across the sensor-to-map and map-to-planner paths. Check command admission failures with a simulated adapter and exercise launch with isolated ROS domains. |
| End-to-end simulation | Reproduce nominal scenarios and injected failures with a pinned world, configuration, vehicle model and seed. |

Use pytest for Python, GoogleTest for C++, and ROS 2 launch tests for
inter-process behavior. Record collision counts, minimum obstacle clearance,
volume and coverage explored, route length, planning and mapping latency,
mission completion, localization error, CPU and peak memory. A successful
simulation is evidence for its documented scenario and configuration.

See [simulation scenarios](simulation-scenarios.md) for the coverage plan.
