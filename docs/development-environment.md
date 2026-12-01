# Development environment

The development target is Ubuntu 24.04 LTS (amd64), ROS 2 Jazzy and Gazebo
Harmonic. Phase 0 uses PX4 SITL v1.18.0. The Docker smoke checks run on an
amd64 Linux engine, including Docker Desktop in Linux container mode. They
use separate containers for ROS and the PX4 simulation so each can be
diagnosed independently.

## ROS 2 and colcon

From the repository root, build and run the ROS check. These commands work
from Bash or PowerShell. The first build downloads the upstream ROS image
and installs development tools and the ROS 2 demo publisher.

```sh
docker build --file scripts/phase0/Dockerfile.ros --tag forestpilot-phase0-ros:local .
docker run --rm --init forestpilot-phase0-ros:local
```

The check confirms Ubuntu 24.04 and ROS 2 Jazzy, builds and runs a disposable
C++ package with colcon, and receives a message from a separate ROS 2 process
over Fast DDS. It prints the tool versions and exits with a nonzero status
if a check fails.

## Ubuntu installation

Use the upstream Jazzy installation instructions to configure the ROS apt
repository and install `ros-jazzy-desktop` and `ros-dev-tools`. Install
`ros-jazzy-ros-gz` for the supported Jazzy–Harmonic pairing. Gazebo's standalone
distribution is also available for PX4, which uses the OSRF runtime for its
prebuilt simulation. Follow the PX4 packaging instructions if using the
prebuilt Noble amd64 package directly on Ubuntu.

- [ROS 2 Jazzy Ubuntu installation](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Installation/Ubuntu-Install-Debs.rst)
- [Gazebo installation with ROS](https://gazebosim.org/docs/latest/ros_installation/)
- [Prebuilt PX4 SITL for Ubuntu](https://docs.px4.io/v1.18/en/simulation/px4_sitl_prebuilt_packages#deb-packages-ubuntu)

To run the ROS check on Ubuntu, install the demo package and the C++
toolchain in addition to the ROS setup above.

```bash
sudo apt install build-essential cmake python3-colcon-common-extensions ros-jazzy-demo-nodes-cpp
bash scripts/phase0/check-ros.sh
```

## Building ForestPilot packages

Phase 0 has no ForestPilot runtime packages. Once those packages are
available, use the commands below from the repository root on Ubuntu.
Initialize rosdep once on a new installation using `sudo rosdep init`.

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
colcon build --symlink-install
colcon test
colcon test-result --verbose
```

The [development checklist](../TODO.md) tracks when a ForestPilot launch
becomes available.
