# Simulation and hardware separation

Both deployments use the same normalized interfaces and navigation
components. Bringup chooses the data source, clock, adapter and configuration
for the selected profile.

| Concern | Simulation | Hardware |
| --- | --- | --- |
| Sensor sources | Gazebo sensors through `ros_gz_bridge`. | Drivers with measured calibrations and timestamps. |
| Localization | Ground-truth odometry initially, with an explicit simulated source. | A validated estimator with measured uncertainty and validity reporting. |
| Time | Gazebo `/clock` for ROS data and monotonic liveness tracking. | ROS acquisition time, synchronized with sensor and flight controller clocks. |
| Vehicle transport | PX4 SITL uXRCE-DDS on the simulation machine or isolated environment. | A supported flight-controller transport with monitored link health. |
| Vehicle geometry and limits | Simulation model and scenario configuration. | Measured dimensions and verified motion limits. |
| Loss response | Exercised on the selected PX4 SITL configuration. | Verified for the actual vehicle, conditions and controller configuration. |

The simulation profile is the first deployment target. Hardware validation
requires sensor extrinsics, estimator verification, flight-controller
failsafes and manual override tests. Maintain independent settings for
simulation and hardware. See the [hardware requirements](../hardware/hardware-requirements.md)
for the evidence needed before integration.

The Phase 1 Gazebo rig exercises the core with IMU, simulation time and
ground-truth odometry. The forest simulation uses the same ROS profile with
live X500 sensor data and PX4 vehicle status. [Simulation profiles](../../simulation/README.md)
