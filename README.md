# ForestPilot

ForestPilot is a simulation-first project for autonomous UAV exploration of
unknown 3D forest environments. The design keeps perception, localization,
mapping, planning and safety independent of Gazebo and PX4. Space remains
unknown until observed, and ordinary navigation may only use verified free
space.

The project is in Phase 1. See the [development checklist](TODO.md) for scope
and acceptance criteria.

## Design and verification

- [Development setup and smoke checks](docs/development-environment.md)
- [Gazebo and PX4 simulation profiles](simulation/README.md)
- [System overview](docs/architecture/system-overview.md)
- [ROS 2 packages](docs/architecture/ros2-packages.md)
- [Data flow and interfaces](docs/architecture/data-flow.md)
- [Testing strategy](docs/testing/testing-strategy.md)
- [Hardware requirements](docs/hardware/hardware-requirements.md)

The [ROS 2 workspace](ros2_ws/src/README.md) contains the Phase 1 packages.

## License

ForestPilot is distributed under the [MIT License](LICENSE).
