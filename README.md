# ForestPilot

**Simulation-first autonomy for UAVs exploring unmapped forests.**

ForestPilot is building a navigation stack that can map an unfamiliar 3D
environment, choose where to explore next and plan motion through observed
free space. The ROS 2 core receives data through Gazebo and PX4 adapters, so
the safety and navigation components can be tested independently.

[Quick start](#quick-start) · [Current capabilities](#current-capabilities) ·
[Architecture](#architecture) · [Roadmap](#roadmap)

## Quick start

Run these commands from the repository root in Bash or PowerShell. Use Docker
with an amd64 Linux engine, including Docker Desktop in Linux container mode.

```sh
docker build --file scripts/phase1/Dockerfile --tag forestpilot-phase1:local .
docker run --rm --init --mount "type=bind,source=${PWD}/ros2_ws,target=/workspace,readonly" forestpilot-phase1:local
```

The first build downloads Gazebo and compiles the matching PX4 message
definitions. The check then builds the ROS 2 workspace, runs its tests and
verifies the live Gazebo bridge and PX4 status adapter. The recorded run built
**11 packages** and passed **14 tests**. [Verification record](docs/development-environment.md#phase-1-verification-record)

For a native Ubuntu 24.04 setup or a headless X500 SITL run, see the
[development guide](docs/development-environment.md) and
[simulation commands](simulation/README.md).

## Current capabilities

| Area | Phase 1 result |
| --- | --- |
| Sensor and localization monitoring | Validates IMU and odometry frames, samples and timestamps. Reports invalid or stale input, including when simulation time pauses. |
| Gazebo Harmonic | A stationary sensor rig supplies simulation time, IMU and ground-truth odometry to the ROS 2 core. |
| Mapping and navigation | Defines a sparse 3D occupancy snapshot, exploration states and timed trajectory and clearance interfaces. |
| PX4 SITL 1.18.0 | The X500 boots in Gazebo. A typed ROS 2 publisher exercises status translation and telemetry expiry in the read-only PX4 adapter. |

## Architecture

The diagram shows the sensor path exercised by the Phase 1 Gazebo check.

```mermaid
flowchart TD
    Gazebo["Gazebo sensor rig"] -->|"Simulation time, IMU and odometry"| Bridge["ROS–Gazebo bridge"]
    Bridge --> IMU["IMU monitor"]
    Bridge --> Odom["Localization monitor"]
    IMU -->|"Input health"| Safety["Safety supervisor"]
    Odom -->|"Input health"| Safety
    Safety --> Status["ROS 2 safety status and events"]
```

Navigation treats unobserved space as unknown. Future motion authorization
requires fresh input health and independent clearance for the exact trajectory
and map revision. [Safety architecture](docs/architecture/safety-architecture.md)

- System design and package responsibilities. [System overview](docs/architecture/system-overview.md) · [ROS 2 package graph](docs/architecture/ros2-packages.md)
- Message contracts and coordinate frames. [Data flow](docs/architecture/data-flow.md) · [Shared interfaces](docs/architecture/ros2-interfaces.md) · [Coordinate conventions](docs/architecture/coordinate-systems.md)
- Source layout, test coverage and hardware criteria. [ROS 2 workspace](ros2_ws/src/README.md) · [Testing strategy](docs/testing/testing-strategy.md) · [Hardware requirements](docs/hardware/hardware-requirements.md)

## Roadmap

Phases 0 and 1 are complete. Phase 2 connects the simulated X500 to ROS 2
through Micro XRCE-DDS and validates the vehicle's sensor topics. Later
milestones cover 3D mapping from observations, frontier selection and
autonomous navigation in simulated forests. [Development checklist](TODO.md)

## License

ForestPilot is distributed under the [MIT License](LICENSE).
