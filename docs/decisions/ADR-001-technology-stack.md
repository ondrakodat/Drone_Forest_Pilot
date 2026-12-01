# ADR-001 · Development platform and technology stack

**Status** — Accepted for the development baseline.

## Decision

Target Ubuntu 24.04 LTS amd64 with ROS 2 Jazzy and Gazebo Harmonic.
For headless Phase 0 verification, use Docker and the upstream ROS 2 and
PX4 images. Use PX4 SITL v1.18.0 with the upstream X500 model. Keep the
development environment on the ROS 2 Jazzy Ubuntu Python interpreter
and toolchain. Use ament, colcon and CMake to build Python and C++ packages.

When integrating PX4 telemetry, pair the firmware with matching
`px4_msgs` definitions and Micro XRCE-DDS Agent v2.4.3 for Jazzy's Fast
DDS 2.x. Keep the PX4 defaults for the DDS client major version. Verify
the end-to-end bridge against the matching firmware during integration.

Start visualization in RViz2. Evaluate OpenCV and PCL when image
processing and point-cloud needs justify them. Choose future SLAM and
web visualization dependencies in their implementation phases.

## Consequences

The Ubuntu release and ROS distribution determine supported binary
dependencies. The official ROS Gazebo combination is Harmonic, while
PX4's packaged SITL provides its own Harmonic runtime. A package,
middleware or firmware update requires a repeat of the relevant smoke
checks. The X500 startup check does not exercise navigation or an
offboard control path.

- [ROS 2 Jazzy installation](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Installation/Ubuntu-Install-Debs.rst)
- [Gazebo and ROS compatibility](https://gazebosim.org/docs/latest/ros_installation/)
- [PX4 prebuilt SITL](https://docs.px4.io/v1.18/en/simulation/px4_sitl_prebuilt_packages)
- [PX4 DDS version selection](https://docs.px4.io/v1.18/en/middleware/uxrce_dds#version-selection)
