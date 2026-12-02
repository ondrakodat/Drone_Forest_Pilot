# ForestPilot

**Simulation-first UAV navigation in unfamiliar 3D environments.**

ForestPilot is building a navigation stack that can map an unfamiliar 3D
environment, choose where to explore or follow a selected moving track, and
plan motion through observed free space. Gazebo and PX4 provide inputs
through ROS 2 adapters. Forest layouts and an indoor warehouse exercise the
same mapping and navigation core.

[Quick start](#quick-start) · [Current capabilities](#current-capabilities) ·
[Architecture](#architecture) · [Roadmap](#roadmap)

## Quick start

Run these commands from the repository root in Bash or PowerShell. Use Docker
with an amd64 Linux engine, including Docker Desktop in Linux container mode.

```sh
docker build --file scripts/phase1/Dockerfile --tag forestpilot-phase1:local .
docker build --file scripts/phase2/Dockerfile --tag forestpilot-phase2:local .
docker compose -f simulation/compose.yaml up -d
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh python3 /checks/check-vehicle.py connected
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh python3 /perception-checks/check-perception.py live
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh python3 /mapping-checks/check-mapping.py live
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh python3 /clearance-checks/check-clearance.py live
docker compose -f simulation/compose.yaml down
```

The checks confirm live PX4 telemetry, normalized sensor streams, a depth
occupancy map and trajectory collision rejection in the default
medium-density forest. [Simulation guide](simulation/README.md)

The development guide covers native Ubuntu 24.04 setup and the ROS 2 test
suite. [Development environment](docs/development-environment.md)

## Current capabilities

| Area | Implemented capability |
| --- | --- |
| Sensor and localization monitoring | Validates IMU and odometry frames, samples and timestamps. Reports invalid or stale input, including when simulation time pauses. |
| Localization in RViz | Visualizes the accepted Gazebo pose and vehicle orientation with acquisition-stamped TF. The launch accepts a replaceable odometry source. |
| Camera and LiDAR processing | Projects calibrated metric depth into optical XYZ and transforms filtered LiDAR returns into the configured ROS frame. |
| Gazebo Harmonic | Seven forest layouts and an indoor warehouse run the X500 with live RGB, depth, LiDAR, IMU and ground-truth odometry. |
| 3D mapping | Builds a sparse occupancy map from depth and acquisition-time TF, with batched C++ updates for hits and free-space rays. RViz shows free and occupied voxels, map bounds and a horizontal slice. |
| Static collision checks | Evaluates the entire padded vehicle sweep against the latest fresh occupancy revision and rejects occupied, unknown or exterior space. |
| Frontier exploration | Groups boundaries with unknown space and selects a reachable observation pose with a known-free geometric preview. Reports mission state and progress. |
| Selected-target follow | Uses an external position track to propose bounded, direct approach goals at the current altitude. Withdraws the goal when the track expires, the approach is blocked, or the target reaches the stand-off distance. |
| Path planning | Searches known free space in 3D and publishes bounded timed candidates using measured velocity, motion limits and static clearance. |
| Navigation safety | Validates motion candidates independently, issues short-lived permission, revokes it on faults and publishes semantic Hold or Land requests when applicable. |
| PX4 SITL 1.18.0 | The DDS adapter normalizes live X500 status and battery data. The opt-in C++ Offboard adapter executes authorized position samples and requests Hold or Land. |

## Architecture

The diagram shows the inputs verified in the headless forest simulation.

```mermaid
flowchart TD
    Gazebo["X500 in Gazebo"] -->|"Simulation time and sensor data"| Bridge["ROS–Gazebo bridge"]
    Bridge --> IMU["IMU monitor"]
    Bridge --> Odom["Localization monitor"]
    Bridge --> Perception["Camera and LiDAR processors"]
    Perception --> Observations["Normalized images and XYZ clouds"]
    Observations --> Mapping["3D occupancy mapper"]
    Odom -->|"Acquisition-stamped TF and health"| Mapping
    IMU -->|"Input health"| Safety["Safety supervisor"]
    Odom -->|"Input health"| Safety
    Safety --> Status["ROS 2 safety status and events"]
    PX4["PX4 SITL"] -->|"Vehicle telemetry"| DDS["Micro XRCE-DDS Agent"]
    DDS --> Adapter["PX4 telemetry adapter"]
```

Navigation treats unobserved space as unknown. The safety supervisor requires
fresh prerequisites and independent clearance for the exact trajectory and
map revision before granting a lease. [Safety architecture](docs/architecture/safety-architecture.md)

- System design and package responsibilities. [System overview](docs/architecture/system-overview.md) · [ROS 2 package graph](docs/architecture/ros2-packages.md)
- Message contracts and coordinate frames. [Data flow](docs/architecture/data-flow.md) · [Shared interfaces](docs/architecture/ros2-interfaces.md) · [Coordinate conventions](docs/architecture/coordinate-systems.md)
- Estimator inputs, transform ownership and the viewer. [Localization decision](docs/decisions/ADR-004-localization-sources.md) · [RViz instructions](simulation/README.md#view-localization-in-rviz2)
- Source layout, test coverage and hardware criteria. [ROS 2 workspace](ros2_ws/src/README.md) · [Testing strategy](docs/testing/testing-strategy.md) · [Hardware requirements](docs/hardware/hardware-requirements.md)

## Roadmap

The simulation baseline includes frontier selection, timed local trajectories,
independent navigation supervision and an opt-in PX4 SITL command adapter.
The follow mode accepts an explicitly selected position track. Onboard
person and vehicle detection, identity tracking and prediction of dynamic
obstacles are separate roadmap items.
[Try the follow mode](simulation/README.md#follow-a-selected-track)
[Development checklist](TODO.md)

## License

ForestPilot is distributed under the [MIT License](LICENSE).
