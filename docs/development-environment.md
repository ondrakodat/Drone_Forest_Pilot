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

## Gazebo and PX4 SITL

From the repository root, run the upstream PX4 Gazebo image in headless mode.
The first run downloads the image and its packaged simulator dependencies.
The check uses an isolated container with no external network or published ports.

```sh
docker run --rm --init --network none --mount "type=bind,source=${PWD}/scripts/phase0/check-sitl.sh,target=/check-sitl.sh,readonly" --entrypoint bash px4io/px4-sitl-gazebo:v1.18.0 /check-sitl.sh
```

The script verifies the installed versions, waits for PX4 to finish its
startup script and independently queries the Gazebo world for `x500_0`.
It prints the PX4 and Gazebo logs on failure. This startup check leaves the
simulated vehicle disarmed and runs without a ground station or a DDS
agent. PX4 telemetry over ROS 2 is a Phase 2 integration check.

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

Build the available ForestPilot packages from the repository root on Ubuntu.
Initialize rosdep once on a new installation using `sudo rosdep init`.

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
colcon build
colcon test
colcon test-result --verbose
```

Source `install/local_setup.bash` in the workspace terminal to launch the core.

```bash
source install/local_setup.bash
ros2 launch forestpilot_bringup core.launch.py profile:=simulation
```

The simulation profile expects `/clock` and simulated IMU and odometry on the
instance's input topics. The hardware profile uses ROS wall time and expects
the same input contracts from external drivers. Both profiles start the same
sensor monitor, localization monitor and safety supervisor. A launch parameter
`namespace:=...` scopes the relative topics. Pass a full ROS parameter file
with `config:=...` to override the selected profile.

From the repository root on Windows or Linux, the following commands
build and test the workspace in a clean Jazzy container.

```sh
docker build --file scripts/phase1/Dockerfile --tag forestpilot-phase1:local .
docker run --rm --init --mount "type=bind,source=${PWD}/ros2_ws,target=/workspace,readonly" forestpilot-phase1:local
```

The container also launches the monitoring core and verifies valid input,
rejection of a bad IMU sample, recovery and expiry with a paused ROS clock.

## Phase 0 verification record

Both checks passed on 2026-12-01 in amd64 Linux containers on Docker Desktop
29.9.3 for Windows.

| Check | Tested versions | Result |
| --- | --- | --- |
| ROS and colcon | Ubuntu 24.04.5, ROS 2 Jazzy, ROS CLI 0.32.14, Fast DDS RMW 8.4.5, colcon core 0.21.3, Python 3.12.3, CMake 3.28.3, GCC 13.3.0 | Built and ran one disposable C++ package. A ROS 2 subscriber received `Hello World: 1` from the demo publisher. |
| Gazebo and PX4 | Ubuntu 24.04.5, Gazebo Harmonic with Gazebo Sim 8.15.0, PX4 SITL 1.18.0 | PX4 startup completed and the Gazebo default world listed `x500_0`. The upstream model emitted SDFormat warnings about `gz_frame_id`. |

Registry digests used for this run

- ROS base image `sha256:5147d3ae250ce754afd399f6bfec15b33dd4e473ca357e30432a3182031bfad6`
- PX4 Gazebo image `sha256:3b8c020d54dc23f508e90ba39566611a2606138aface2a6404991648382e1a52`
