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
agent. The forest simulation runs the live DDS path and the ROS 2 sensor
bridge. [Forest simulation commands](../simulation/README.md#px4-x500-in-a-forest)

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
Build the matching PX4 message definitions in a separate underlay first.

```bash
mkdir -p ~/forestpilot_px4_ws/src
git clone --branch v1.18.0 --depth 1 https://github.com/PX4/px4_msgs.git ~/forestpilot_px4_ws/src/px4_msgs
source /opt/ros/jazzy/setup.bash
cd ~/forestpilot_px4_ws
colcon build
```

In the ForestPilot repository terminal, source both environments. The
explicit rosdep skip below uses the versioned source underlay for `px4_msgs`.

```bash
source /opt/ros/jazzy/setup.bash
source ~/forestpilot_px4_ws/install/local_setup.bash
cd ros2_ws
rosdep update
rosdep install --from-paths src --ignore-src --skip-keys px4_msgs --rosdistro jazzy -y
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
instance's input topics. The [Gazebo launch](../simulation/README.md) supplies
these inputs. The hardware profile uses ROS wall time and expects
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

The container builds the matching PX4 message definitions and all ForestPilot
packages. Its checks exercise the monitoring core with a driven and paused
ROS clock, the Gazebo input bridges, and PX4 status translation and expiry
with a typed ROS 2 publisher.

Use separate terminals to run the PX4 telemetry adapter and inspect the
normalized output from its v1.18.0 input.

```bash
ros2 run forestpilot_px4 px4_telemetry --ros-args -r __ns:=/forestpilot
ros2 topic echo --once /forestpilot/vehicle/state forestpilot_interfaces/msg/VehicleState
```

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

## Phase 1 verification record

The workspace passed on 2026-12-01 in the Jazzy Docker environment above.
All 11 ForestPilot packages built and all 14 tests passed. The ROS 2 CLI
received the supervisor's degraded status after input expiry.

| Check | Result |
| --- | --- |
| Monitoring core | Detected an invalid IMU sample, recovered on valid input and expired IMU and odometry when the ROS clock paused. |
| Gazebo bridge | The headless world supplied simulation time, IMU and ground-truth odometry with `odom` and `base_link`. The supervisor reported healthy inputs. |
| PX4 adapter | A typed `px4_msgs` v1.18.0 ROS publisher exercised status translation and timeout on the versioned topic. The X500 SITL boot passed separately. |

## Phase 2 verification record

The forest checks passed on 2026-12-01 in Linux containers on Docker Desktop
29.9.3 for Windows. The run used ROS 2 Jazzy, Gazebo Sim 8.15.0, PX4 SITL
1.18.0 and Micro XRCE-DDS Agent 2.4.3. All 11 ForestPilot packages built and
all 14 workspace tests passed. [PX4 DDS version guidance](https://docs.px4.io/v1.18/en/middleware/uxrce_dds#version-selection)

| Check | Result |
| --- | --- |
| Layout reproducibility | Generating each of the seven layouts twice yielded byte-identical SDF. All seven started with the X500 disarmed. |
| Live PX4 telemetry | In all seven layouts, ROS received advancing `VehicleStatus` timestamps on `/fmu/out/vehicle_status_v4` and ForestPilot reported a connected, disarmed vehicle. |
| Sensor publication | All layouts supplied the expected IMU and odometry frames, RGB, finite depth samples and both camera intrinsics with advancing timestamps. The core reported healthy IMU and localization inputs. |
| Stop and restart | Stopping the SITL service in the medium forest expired vehicle status. Restarting it restored telemetry and sensor streams while the ROS service kept running. |

PX4 reported the upstream SDFormat `gz_frame_id` warning and the absence of
a ground-control connection during the disarmed run. [Reproduce the live checks](../simulation/README.md#verify-the-live-simulation-and-restart)

## Phase 3 verification record

The Jazzy workspace built all 11 packages and passed 21 tests on 2026-12-01.
The existing ROS core, Gazebo bridges and PX4 adapter checks also passed.
The live perception check passed in all seven forest layouts.

| Check | Result |
| --- | --- |
| Camera normalization | Tests cover padded BGR, big-endian millimetre depth, invalid pixels, malformed dimensions and mismatched or unsupported calibration. The live RGB, metric depth, matching calibration and optical XYZ streams kept their acquisition stamps. |
| LiDAR normalization | Tests cover padded organized clouds, byte order, malformed or overlapping XYZ fields, range filtering and TF2 lookup at scan time. The live output contained finite XYZ in `base_link`. |
| Alignment with IMU | For each live camera stream and the LiDAR stream, the probe found a matching IMU sample or samples within 50 ms on both sides. TF2 resolved the camera and LiDAR mounts relative to `imu_link`. |
| Stream outage | Stopping the medium-forest SITL service made camera and LiDAR inputs unavailable. Restarting it restored normalized data and IMU alignment. |

[Reproduce the Phase 3 checks](../simulation/README.md#verify-normalized-camera-and-lidar-data)

### Camera image work with no subscribers

On 2026-12-03, a standalone ROS 2 camera processor accepted 60 frames
per stream after six warm-up frames. Both builds used RGB8 at 1920 × 1080
and 16-bit depth at 640 × 480 with zero output subscribers. The timings
cover the receive callbacks with already decoded input messages. The
table reports the middle run value from three alternating runs.

| Callback | Previous median | Updated median | Previous p95 | Updated p95 |
| --- | ---: | ---: | ---: | ---: |
| RGB | 1.775 ms | 0.026 ms | 2.370 ms | 0.052 ms |
| Depth and projection | 2.519 ms | 1.488 ms | 3.611 ms | 2.571 ms |

The receive callbacks keep input health checks and depth projection
active. Each image publisher creates and publishes its output when a
subscriber matches. In the live open-forest test, occupancy and its RViz
products arrived with no image subscribers. A subsequently connected
subscriber received normalized RGB, synchronized metric depth and
calibration, optical XYZ and the same IMU alignment checks.

## Phase 4 verification record

The Jazzy workspace built all 11 packages and passed 21 tests on 2026-12-01.
The existing core, Gazebo bridges, PX4 adapter and forest perception checks
also passed.

| Check | Result |
| --- | --- |
| Live localization | In the medium-density forest, Gazebo odometry, normalized odometry, pose and dynamic TF agreed at the acquisition stamp. TF2 resolved the IMU, camera and LiDAR from `odom` at that stamp. |
| Outage and recovery | The localization watchdog reported `STALE` after SITL stopped and the simulation clock paused. Starting SITL again restored live pose, orientation and TF. |
| Alternate source | A ROS publisher on a remapped topic produced a known translation and a normalized 90-degree yaw. The monitor withheld outputs for an invalid child frame and accepted fresh odometry after the simulation clock moved backwards. |
| Hardware profile | The monitor subscribed to the configured external odometry and left TF publication to its provider. The check used an isolated ROS graph. |
| RViz2 | RViz2 14.1.24 rendered the live position arrow and frame axes in `odom` using a virtual display. The display reported `Global Status: Ok`. The desktop launch recipe also received pose from the standalone sensor rig. |

[Reproduce the localization and RViz checks](../simulation/README.md#view-localization-in-rviz2)

## Phase 5 verification record

On 2026-12-01, all 11 ROS 2 Jazzy packages built and 26 tests passed in
Docker Desktop Linux containers. The mapper produced occupied voxels at
known trunks in the medium, isolated-tree and dense forests. The live
snapshots kept unobserved cells unknown. Injected invalid depth, missing
acquisition-time TF and invalid localization left the last map unchanged.
Clock rewind published an empty revision and subsequent scans populated the
new epoch. Pending scans from before a localization fault were discarded.

The headless medium-forest probe measured 24 consecutive updates with 0.4 m
voxels, a 0.25 s wall-time integration period and up to 384 free-space rays
per scan. The recorded snapshot had 193 free, 511 occupied and 201,796
unknown cells. The median input cloud contained 12,736 points.

| Metric | Measurement |
| --- | --- |
| Cloud decode, depth filtering and transform | 4.232 ms median, 8.704 ms p95 |
| Occupancy ray update | 21.074 ms median, 28.541 ms p95 |
| Build and publish snapshot, markers and slice | 10.286 ms median, 18.608 ms p95 |
| Update frequency seen by the probe | 3.50 per wall second and 13.01 per simulated second |
| Mapper process memory | 80,336 KiB resident and 81,480 KiB peak at the end of the run |
| Sparse voxel dictionary table | 36,952 bytes for the table allocation |

RViz drew the occupied and free voxels, depth points, coordinate frames,
vehicle pose and the horizontal slice. The optional slice rendered in the
software OpenGL environment with a GLSL sampler warning.
[Reproduce the mapping benchmark and view](../simulation/README.md#verify-and-view-the-3d-occupancy-map)

## Phase 6 static clearance verification

On 2026-12-01, all 11 ROS 2 Jazzy packages built and 31 tests passed in
Docker Desktop Linux containers. The live clearance probe rejected a path
through a mapped obstacle in the medium, isolated-tree and dense forests.
Each response matched the requested live map revision. The map probe also
verified that revisions continued advancing with the new identifiers.

| Check | Result |
| --- | --- |
| Point and continuous volume | Unit tests covered a point, a stationary envelope, an obstacle between samples, tangency, diagonal separation, added uncertainty and map boundaries. |
| Controlled ROS service | Returned `CLEAR` for an entirely observed free route and rejected an occupied centre path, footprint-only contact, unknown space and exterior space. Diagnostics reported the intersected voxel. Invalid frames and expired candidates were rejected. |
| Map lifecycle | Rejected stale, malformed and superseded revisions. Repeating a revision during a paused simulation clock could not renew it. The service recovered on a valid new map after clock rewind. |

The simulation verifies static geometry for the X500 envelope. Moving
obstacles and stopping-distance checks remain future work.
[Reproduce the clearance checks](../simulation/README.md#verify-trajectory-clearance)

## Phase 7 exploration verification

On 2026-12-01, all 11 ROS 2 Jazzy packages built and 35 tests passed in
Docker Desktop Linux containers. The existing core, Gazebo bridges and
PX4 adapter checks passed as well.

| Check | Result |
| --- | --- |
| Frontier and route search | Known free-to-unknown faces formed two groups in the controlled corridor map. The selected pose had visible unknown neighbours and a preview accepted by the independent ROS clearance service. The separated group lacked a verified viewpoint. |
| Mission lifecycle | Verified target-bound start and arrival feedback, replacement after a blocked report, target withdrawal after map changes, low-confidence pause, operator pause, clock rewind and recovery. Terminal results included a summary for completion, stagnation and abort. |
| Live forest maps | In medium, isolated-tree and dense forests, the stationary vehicle's known-free map failed to cover a safe start connection. The service published no target and did not declare the map complete. |
| RViz | The controlled corridor rendered both frontier centroids, the observation arrow and the preview route using the mapping view's frontier displays. |

[Reproduce the exploration checks](../simulation/README.md#verify-frontier-exploration)

## Phase 8 path planning verification

On 2026-12-02, all 11 packages built under ROS 2 Jazzy and 42 tests passed.
The existing core, Gazebo bridges and PX4 adapter checks passed.

| Check | Result |
| --- | --- |
| Global search | A* found a known-free detour through an opening above the straight route. The unit tests also covered a narrow opening at the padding limit, unknown space and deterministic search limits. |
| Local trajectory | The ROS fixture checked the initial velocity rotated from `base_link`, increasing sample timestamps, speed and acceleration limits, and a stop at the local endpoint. The independent clearance service accepted the same candidate ID and map revision. |
| Rejection and recovery | An unknown wall and an obstacle in the stopping corridor revoked the candidate. A new localization pose rebuilt the route. Excess uncertainty, input expiry, simulation clock rewind and goal cancellation withdrew the previous output. Fresh inputs restored proposals after recovery. |
| Live Gazebo | The planner launched with the medium-density forest. The stationary X500 lacked a fully observed start envelope, so exploration withheld the goal and the planner retained a zero trajectory ID. The controlled ROS fixture exercised successful proposals. |

[Reproduce the planning checks](../simulation/README.md#verify-path-planning)

## Phase 9 navigation safety verification

On 2026-12-02, all 11 packages built under ROS 2 Jazzy and 44 tests passed.
The existing core, Gazebo bridges, PX4 adapter and Phase 8 planning checks
passed.

| Check | Result |
| --- | --- |
| Permission | The controlled ROS fixture granted a short lease only for the matching candidate and map revision after recovery dwell. It refused malformed timestamps, excessive speed, unknown stopping space, stale candidates and a stale planner. An isolated run without the clearance service withheld permission. |
| Stop and recovery | The fixture revoked active permission on invalid localization and reported Hold. Observed Hold cleared the request. A simulated unconfirmed Hold escalated to Land. An armed link loss, critical battery and autopilot failsafe each latched an emergency. Operator reset required fresh exit from Offboard and a cleared severe fault. Clock rewind discarded prior admission data. |
| Live Gazebo and PX4 SITL | The disarmed X500 reported valid sensor and vehicle data in the medium forest. Permission stayed denied. Stopping SITL expired the link and still yielded no permission. Hold and Land responses were verified through ROS messages and synthetic mode feedback in the controlled fixture. |

[Reproduce the safety checks](../simulation/README.md#verify-navigation-safety)

## Phase 10 PX4 SITL verification

On 2026-12-02, the ROS 2 Jazzy workspace built all 11 packages and passed
47 tests. The checked runtime used the PX4 SITL 1.18.0 container, the pinned
PX4 ROS message definitions and the existing Micro XRCE-DDS agent.

| Check | Result |
| --- | --- |
| Telemetry and frames | The DDS service and versioned telemetry were available. The ROS graph reported vehicle state, charge fraction, local pose and land detection. Vehicle state expired after SITL stopped. Unit tests covered translation, heading rotation, loss of frame alignment and exact lease matching. |
| Controlled motion and veto | The open forest fixture kept the start inhibited while disarmed. After stock PX4 takeoff and Hold, the independently cleared candidate moved the X500 east by at least 0.18 m in Gazebo. Withdrawal stopped setpoint output, and PX4 acknowledged and confirmed Hold. |
| Control link loss | In a fresh test, the runner stopped the command adapter during confirmed Offboard. PX4 detected the missing heartbeat and entered Return under its SITL failsafe configuration. It landed and disarmed. |
| Scope | The routed movement used a controlled occupancy fixture with live odometry and telemetry. A moving mission with a changing live map and flight on physical hardware require separate verification. |

[Reproduce the SITL command checks](../simulation/README.md#verify-the-px4-sitl-command-path)

## Offboard adapter timing

On 2026-12-02, the same open-forest motion fixture ran once with each
adapter on Docker Desktop. Gazebo, the camera and LiDAR bridges, mapping
and the safety supervisor ran alongside the command adapter. The fixture
measured setpoint arrivals and the withdrawal event on its monotonic
clock. The configured adapter timer was 50 ms for both runs.

| Adapter | Setpoints before withdrawal | Interarrival p99 | Maximum gap | Withdrawal to inhibit diagnostic | Setpoints observed after withdrawal |
| --- | ---: | ---: | ---: | ---: | ---: |
| Python | 116 | 151.05 ms | 203.03 ms | 31.75 ms | 0 |
| C++ | 124 | 156.14 ms | 157.18 ms | 1.19 ms | 0 |

Both variants confirmed Hold after withdrawal and kept the topic quiet
after confirmation. The C++ adapter also handles explicit withdrawal in a
subscription callback, so the diagnostic timing reflects that change as
well as the language migration. Interarrival times include scheduling
and DDS delivery to the observer. The 50 ms update period still produces
longer observed gaps under this workload. Measure the same deadlines on
the target Linux companion under its flight workload before assigning a
real-time guarantee.

The C++ workspace built all 11 packages and `colcon test-result` reported
50 passing results. The separate stream-loss run verified that PX4
entered Return when the C++ adapter stopped. An earlier attempt timed out
waiting for a PX4 service acknowledgement. The adapter withheld setpoints
and PX4 confirmed Hold.

[Reproduce the timing measurement](../simulation/README.md#verify-the-px4-sitl-command-path)

## Voxel ray traversal timing

On 2026-12-02, the deterministic replay ran 40 measured updates after
four warm-up updates. Each update had 12,736 endpoints and selected up to
384 free-space rays. Both versions wrote the same occupancy after every
scan. The benchmark printed the same SHA-256 digest and ended with 13,811
observed voxels in each version.

| Metric | Python integration | Batched C++ integration |
| --- | ---: | ---: |
| Replay integration, median | 36.832 ms | 4.213 ms |
| Replay integration, p95 | 44.933 ms | 5.218 ms |
| Live Gazebo integration, median | 36.166 ms | 2.528 ms |
| Live Gazebo integration, p95 | 56.904 ms | 3.470 ms |
| Live Gazebo publication, p95 | 77.862 ms | 45.904 ms |
| Live update rate | 3.08 Hz | 3.48 Hz |

Integration timing covers endpoint preparation, occupied hits and
free-space traversal. The live figures come from one 24-update run per
version in the medium forest with a configured integration period of
250 ms. Cloud decoding, publication and simulation pacing also affect the
live update rate. The live check observed free, occupied and unknown
voxels and valid RViz products. The fault fixture verified invalid depth,
missing acquisition-time TF, localization loss and recovery, and a clock
rewind. A clean workspace built all 11 packages and passed 52 tests. The
mapper also built and loaded its extension when rebuilt in an existing
workspace.

[Reproduce the mapping benchmark](../simulation/README.md#verify-and-view-the-3d-occupancy-map)

### Deduplicating occupied hits before sorting

The C++ hit pass now groups repeated voxels in a hash set, then sorts the
unique keys before updating the map. The ordered keys preserve the insertion
order consumed by the RViz point lists. The replay timed three alternating
runs of each implementation, with 80 measured updates per run and the
simulator stopped. The LiDAR workload used 2,353 beams from a separate
simulated sensor origin.

| Replay | Earlier median | Updated median | Earlier p95 | Updated p95 |
| --- | ---: | ---: | ---: | ---: |
| Depth | 3.973 ms | 3.548 ms | 5.583 ms | 5.208 ms |
| Depth and LiDAR | 4.819 ms | 4.165 ms | 6.042 ms | 5.945 ms |

The table gives the middle run value for each statistic. Each workload
matched the earlier build's occupancy digest and dictionary insertion order
across every replay map, ending at 13,962 observed voxels with depth and
16,361 with both sensors. The 12 mapping tests passed in the rebuilt package.
A separate clean workspace built 12 packages and passed all 64 tests.

### Occupancy snapshot consumption

On 2026-12-03, the reader benchmark ran 60 measured revisions after
four warm-up revisions. It compared three alternating runs of each
version. The ROS messages were already deserialized. The figures therefore
cover validated snapshot construction and a 0.30 m swept-volume query
inside the consumer. The new reader stores the usual ROS uint32 indices
as Python integers and uses direct bound checks for integer triples.

| Workload | Previous median | Updated median | Previous p95 | Updated p95 |
| --- | ---: | ---: | ---: | ---: |
| Snapshot construction, 1,600 voxels | 11.427 ms | 1.131 ms | 14.275 ms | 1.575 ms |
| Snapshot construction, 18,152 voxels | 132.769 ms | 15.228 ms | 152.817 ms | 18.380 ms |
| Swept-volume query, 18,152 voxels | 0.834 ms | 0.087 ms | 1.431 ms | 0.133 ms |

The table gives the middle run value for each statistic. Both versions
produced the same ordered cell and clearance digest. The benchmark
checked clear, occupied and unknown approaches and their reported cell
counts. Traced Python memory retained by one 18,152-voxel snapshot fell
from 2,862.2 to 1,585.8 KiB. That figure covers the additional snapshot
allocation with the message already in memory.

The optimized snapshot reader also ran the live panoramic-upper
warehouse probe in PX4 SITL. All 12 approaches were geometrically clear.
The follower reported 11 ready goals and the planner reported nine
direct known-free routes in the 12 samples. The supervisor issued zero
positive permissions. Its most frequent denial was a planner report
waiting for a goal on the latest revision. PX4 landed and disarmed.
[Repeat the snapshot benchmark](../simulation/README.md#verify-and-view-the-3d-occupancy-map)

A first open-forest planner revalidation run lost its permission and
returned to Hold before exercising the map updates. The combined
optimized build on a fresh instance completed two planner-generated legs,
moved 0.36 m in Offboard and rebound the same executing trajectory on two
clear map revisions in 94.79 ms and 87.16 ms. A blocked revision inhibited
setpoints after 34.19 ms with zero late setpoints. PX4 confirmed Hold, then
landed and disarmed.

A clean workspace with both optimizations built all 12 packages and passed
67 tests. The ROS launch, live Gazebo bridge and PX4 DDS smoke checks passed.

## Occupancy publication timing

On 2026-12-02, the publication benchmark alternated changed and unchanged
maps over 40 measured revisions after four warm-up revisions. It timed
message construction and ROS serialization for occupancy, markers and the
horizontal slice. All decoded fields across all revisions produced matching
digests for both map sizes.

| Workload | Previous median | Previous p95 | Cached median | Cached p95 |
| --- | ---: | ---: | ---: | ---: |
| Replay with 1,600 initial voxels | 10.403 ms | 12.477 ms | 3.715 ms | 4.619 ms |
| Replay with 13,800 initial voxels | 92.340 ms | 110.721 ms | 32.940 ms | 43.697 ms |
| Live Gazebo publication | 16.111 ms | 24.337 ms | 6.441 ms | 12.756 ms |

The live figures come from one 24-update run per version in the medium
forest. Both maps published valid RViz products. The fault fixture verified
that a clock rewind published empty occupancy, deleted the free and occupied
markers, and reset the horizontal slice to unknown before mapping new data.
A clean workspace built all 11 packages and passed 53 tests.

[Reproduce the publication benchmark](../simulation/README.md#verify-and-view-the-3d-occupancy-map)

## Native occupancy transport

On 2026-12-02, the publication benchmark compared the cached Python payloads
with the C++ ROS transport on the same grids. All decoded fields matched in
all three outputs across every revision. In the native run, the time before
the publisher call includes C++ construction and ROS serialization.

| Workload | Python p95 | C++ p95 |
| --- | ---: | ---: |
| Publication with 1,600 initial voxels | 4.744 ms | 0.574 ms |
| Publication with 13,800 initial voxels | 37.924 ms | 4.203 ms |

A separate local DDS fixture sent 20 localized depth clouds per second.
The maps each reached 6,924 observed voxels. Delivery starts when the fixture
sends the localized observation and ends in the typed subscriber callback.
Each run measured 30 matched revisions with a 250 ms mapper update period.

| Delivery p95 | Cached Python | C++ transport |
| --- | ---: | ---: |
| Occupancy | 46.048 ms | 37.394 ms |
| Markers | 68.448 ms | 60.144 ms |
| Horizontal slice | 69.142 ms | 60.852 ms |

A shorter polling interval and an attempt on arrival were also tried. Both
increased delivery p95 in their paired runs. The production mapper uses the
existing 250 ms revision cadence with 50 ms polling in this profile. A clean
workspace built 12 packages and passed 53 tests. The fault fixture verified
invalid depth, missing transforms, localization loss and the empty map and
RViz outputs after a clock rewind.

The final medium-forest Gazebo run published 24 measured updates at
3.41 Hz wall time. Publication took 0.647 ms at the median and 4.450 ms at
p95. The clearance service used a live occupancy revision to reject a
swept path through an occupied voxel.

[Reproduce the transport measurements](../simulation/README.md#verify-and-view-the-3d-occupancy-map)

## Selected-target follow in PX4 SITL

On 2026-12-02, the headless `open` scenario used the real follower and
planner with Gazebo odometry, a generated moving track and a fixed synthetic
free corridor. The harness added stationary time around the planned leg to
exercise the existing explicit Offboard start. Clearance and the navigation
lease came from the independent safety graph. The X500 moved 0.18 m east
towards the selected track.

| Observation | Result |
| --- | ---: |
| Track updates stopped to goal withdrawal | 292.30 ms |
| Goal withdrawal to command adapter inhibition | 2.55 ms |
| Track updates stopped to command adapter inhibition | 294.85 ms |
| Setpoints observed after withdrawal | 0 |
| Setpoint interarrival p99 before withdrawal | 106.62 ms |

The test verified that the active trajectory still had time remaining when
it stopped track updates. It then observed Hold, a quiet setpoint stream,
landing and disarm. The fixture accepts broadcast PX4 command acknowledgement
and matching mode telemetry when the paired Hold response is missing.
Continuous trajectory replacement with a live changing map remains a
separate flight test.

[Repeat the selected-target SITL check](../simulation/README.md#verify-a-follow-leg-in-px4-sitl)

## Trajectory handoff in PX4 SITL

On 2026-12-02, the headless `open` scenario used an opt-in safety supervisor
and C++ adapter with a fixed synthetic free corridor. A discontinuous
successor left the incumbent lease and Offboard session in effect. The
supervisor then independently cleared a continuous successor and the
adapter activated it without leaving Offboard. The X500 moved 0.14 m east.
Publishing another map revision caused inhibition and Hold. The X500 landed
and disarmed at the end of the run.

| Observation | Result |
| --- | ---: |
| Valid proposal to adapter activation | 238.83 ms |
| New map publication to adapter inhibition | 75.10 ms |
| Setpoints received between map publication and inhibition | 2 |
| Setpoints received during the quiet period after confirmed Hold | 0 |

Successor candidates came from the fixture. The test covered one map revision
during the successful transition and revocation when that revision changed.
A clean workspace built 12 packages and passed 57 tests. The original safety
fixture also passed invalid input, lease expiry and clock reset checks.
[Repeat the handoff check](../simulation/README.md#verify-trajectory-handoff-in-px4-sitl)

## Planner-generated follow legs in PX4 SITL

On 2026-12-02, the headless `open` scenario used the real follower, planner,
clearance service, safety supervisor and C++ PX4 adapter in a shared
verification namespace. The fixture supplied a generated moving track and a
fixed synthetic free corridor. The planner generated the initial and
successor trajectories without candidate injection from the fixture.

The X500 moved 0.38 m east across both legs and telemetry stayed in Offboard
through the handoff. Publishing another map revision caused inhibition in
57.22 ms. The observer received one more setpoint during that interval and
observed a quiet stream after confirmed Hold. PX4 landed and disarmed.

The default ROS planning fixture also passed A* detour, motion, clearance,
target withdrawal and clock reset checks. A clean workspace built all 12
packages and passed 59 tests.
[Repeat the planner follow check](../simulation/README.md#verify-planner-generated-follow-legs)

## Map revalidation in PX4 SITL

On 2026-12-02, the headless `open` scenario used the real follow and control
nodes with two planner-generated legs, a synthetic target track and a changing
occupancy fixture. Two updates changed voxels outside the swept envelope.
The supervisor obtained independent clearance on each revision, and the same
trajectory continued in Offboard. The X500 moved 0.36 m across both legs.

| Observation | Result |
| --- | ---: |
| First clear map publication to matching planner status and adapter binding | 126.07 ms |
| Second clear map publication to matching planner status and adapter binding | 170.12 ms |
| Obstructed map publication to adapter inhibition | 35.26 ms |
| Setpoints received between obstructed map publication and inhibition | 1 |

The blocked update received no renewed lease. PX4 confirmed Hold, the
setpoint stream stayed quiet, and the vehicle landed and disarmed. The
fixture used synthetic occupancy revisions with the standard 200 ms
permission lease. Live depth maps and updates during a pending handoff
remain separate integration cases.
A clean workspace built 12 packages and passed 62 tests. The original
safety fixture also passed its lease, input expiry and clock reset checks.
[Repeat the map revalidation check](../simulation/README.md#verify-map-revalidation-during-follow)

### Map update during Offboard priming

The `priming-map` fixture renews the permission for a stationary candidate
in PX4 Hold after an Offboard start request. In the 2026-12-03 runs, the
adapter bound the independently cleared map revision 82.41 ms, 134.76 ms and
88.60 ms after publication. The first trajectory setpoint followed
confirmed Offboard, and the X500 moved more than 0.18 m. A subsequent fixture
exercise bound the clear revision in 23.52 ms and inserted an occupied voxel
after movement started. The adapter stopped setpoints in 18.77 ms with
zero late setpoints. PX4 confirmed Hold, landed and disarmed.
The verification on the latest adapter bound a clear revision in 15.57 ms
and inhibited setpoints in 7.51 ms after the occupied revision, again with
zero late setpoints and confirmed Hold, landing and disarm.

The 2026-12-03 `planner-revalidate` run renewed two clear revisions in
118.21 ms and 117.13 ms. The two legs moved the X500 0.39 m. An occupied
revision inhibited the adapter in 30.40 ms, with one setpoint observed
before inhibition. The separate `pending-map` run rejected the obsolete
proposal and inhibited its replacement in 2.37 ms after withdrawal, with
zero late setpoints. Both runs ended in Hold, landing and disarm. The
final `pending-map` rerun also passed, with inhibition in 1.68 ms and zero
late setpoints. Two later `planner-revalidate` attempts ended before the
blocked update. One timed out waiting for a successor and the other lost
PX4 telemetry while in Hold.

### Timed trajectory clearance latency

The clearance query reuses consecutive bounding boxes whose voxels are all
observed free. It still charges the full volume of each segment to the
voxel budget and checks nonfree voxels against each segment. On 2026-12-03,
a 142-sample path with two stationary windows took a median of 1.261 ms
across 60 calls in ROS 2 Jazzy Docker, down from 4.370 ms. The path charged
15,085 voxels in both runs. Another 600 seeded comparisons matched the
result code, detail and charged count while varying path geometry, map
contents, padding and voxel budgets.

### Map update before the Offboard command reply

The warehouse trace on 2026-12-03 showed fresh permission for a new map
revision on the same trajectory while the PX4 mode command was pending.
The adapter still held the earlier revision and stopped when that lease
expired. The `pending-offboard-map` regression forwards the real command
to PX4, holds its successful service response and waits for Offboard mode
telemetry before publishing a harmless occupancy change. With the fix,
the adapter bound independently renewed permission in 17.97 ms. It emitted
no trajectory setpoints until the fixture released the command response.
PX4 then confirmed Offboard, moved more than 0.18 m, confirmed Hold after
withdrawal, landed and disarmed.
[Repeat the pending Offboard check](../simulation/README.md#verify-map-revalidation-during-follow)

### Offboard retry while the first reply is withheld

The `lost-offboard-reply` test keeps the first accepted reply withheld
through the retry. PX4 reports Offboard, and the adapter accepts a new
independently cleared map revision in 11.24 ms. After a single retry,
the adapter receives a paired service reply, confirms the reported mode and
starts publishing trajectory setpoints. The X500 moves more than 0.18 m,
confirms Hold after withdrawal, lands and disarms. The original four-second
confirmation deadline remains in effect.
[Repeat the lost reply check](../simulation/README.md#verify-map-revalidation-during-follow)

## Map update during a pending successor

On 2026-12-02, the `pending-map` PX4 SITL fixture held the real clearance
server's successful response for a proposed successor. A new unobstructed
map revision renewed the incumbent before the fixture released the old
response. No permission or adapter activation referenced the obsolete
successor. A replacement on the new revision moved the X500 without a mode
change. Withdrawing the replacement stopped setpoints in 2.50 ms with no
late setpoints observed. PX4 confirmed Hold, landed and disarmed.
[Repeat the pending successor check](../simulation/README.md#verify-map-revalidation-during-follow)

## Native occupancy decoding

The mapper, planner, explorer, follower, safety supervisor and independent
clearance service share the existing `OccupancyGrid3D` ROS topic and message
type. The navigation subscribers receive its serialized bytes. The mapping
transport uses ROS 2 Jazzy C++ deserialization and builds the sparse index
directly. The reader still checks the frame, stamp, grid bounds, unique
indices and observed states. The typed Python reader remains available
for direct callers and fixtures.

On 2026-12-03, both readers processed the same 25 warehouse snapshots with
16,232 to 18,269 observed voxels. All revisions, header stamps, voxel values,
insertion order and sample clearance results matched. The timings cover
deserialization and construction of the checked snapshot. Each reader
processed each snapshot five times in the same ROS 2 Jazzy container.

| Reader | Median | 95th percentile |
| --- | ---: | ---: |
| Generated Python voxel messages | 60.259 ms | 76.499 ms |
| Native ROS deserialization and indexing | 3.720 ms | 5.341 ms |

Two separate live warehouse runs also measured the interval from receipt of
mapper diagnostics to receipt of the matching adapter diagnostic. The
median was 135.76 ms over 20 accepted renewals with typed decoding and
24.05 ms over four accepted renewals with native decoding. These samples
include scheduling, clearance and DDS delivery. Both runs ended before
arrival, with the original adapter still handling the Offboard transition.

## Live exploration in PX4 SITL

On 2026-12-03, the warehouse probe used the real camera and LiDAR occupancy
map, a 0.63 s map publication period and the compact RGB simulation profile.
The explorer selected an observation pose 0.265 m away. The planner and
supervisor agreed on the candidate and live map identity, and PX4 confirmed
Offboard. The adapter accepted three new independently cleared revisions
after Offboard confirmation. Odometry showed 0.063 m of displacement when
the adapter inhibited motion after losing matching permission. PX4
acknowledged and confirmed Hold, landed and disarmed.
A second run selected a 0.263 m leg, confirmed Offboard and recorded
0.032 m of displacement before inhibition. The supervisor reported that
the new revision could not be revalidated within the previous lease.

After native decoding and the pending Offboard fix, a warehouse run
confirmed Offboard for a 0.246 m leg. It reached 0.081 m of displacement
before the explorer selected a new target and withdrew the prior plan.
The short-leg continuity check keeps a started goal while its remaining
direct swept route stays observed free and within the configured limit.
With that check enabled, a 0.214 m test leg kept the original target and
accepted eight live map renewals after Offboard confirmation. The adapter
inhibited after 0.052 m of displacement when the ROS clock failed to advance
for more than the 200 ms permission lifetime. The probe observed Hold,
landing and disarm.

A subsequent headless run used separate state and perception bridges and
15 Hz RGB rendering. During the four-second Offboard command window, the
longest interval between advancing clock messages was 84.37 ms, and the
adapter accepted six renewed revisions. PX4 reported Offboard, but the
service acknowledgement timed out before the adapter could send setpoints.

With the retry and clock handling in place, the latest warehouse run
confirmed Offboard for a 0.290 m leg. It kept the goal, accepted five live
map renewals in Offboard and measured 0.102 m of displacement. The next
map arrived and its independent clearance succeeded while the ROS clock
stamp remained unchanged. The recorder measured 820.17 ms between advancing
clock messages around inhibition. The earlier 200 ms lease expired and
the adapter stopped. PX4 confirmed Hold, landed and disarmed.

In a further run PX4 reported Offboard and accepted six map renewals
while the command was pending. Both paired service replies missed the
original deadline, and the adapter withheld trajectory setpoints. A
run at 5 Hz RGB moved 0.046 m before an 835.83 ms gap in the simulated
clock. At half-speed physics with RGB and shadows disabled, the X500
moved 0.212 m before the full-resolution depth input expired.

### Arrival at a live observation pose

The low-load warehouse run used a 320 × 240 depth stream, the upper
panoramic LiDAR and a real-time factor of 0.5. RGB rendering and shadows
were disabled. The explorer selected a 0.280 m leg from the fused map
and PX4 accepted thirteen live map renewals after confirming Offboard.
The X500 moved 0.186 m, reached the 0.10 m position tolerance and had
0.073 rad of heading error. The explorer accepted measured arrival
4.364 s of simulation time after Offboard confirmation, or 8.93 s of
wall time. It then paused, and PX4 confirmed Hold, landed and disarmed.
The 200 ms lease, sensor watchdogs and independent clearance were in
effect throughout the test.

A rerun of the repository profile accepted 32 renewals in Offboard and
moved 0.269 m on a 0.300 m leg. The candidate's execution window ended
before the probe received confirmed arrival. PX4 returned to Hold,
landed and disarmed.

A second run of the repository profile confirmed arrival on a 0.287 m
leg. PX4 moved 0.232 m and accepted 20 map renewals in Offboard. When
the probe confirmed arrival, the position error was 0.064 m and the
heading error was 0.199 rad. This took 6.510 s of simulation time after
Offboard confirmation, or 13.34 s wall time. PX4 then held, landed and
disarmed. Arrival succeeded in two of the three runs with the low-load
camera and simulation settings.
[Repeat the warehouse exploration probe](../simulation/README.md#exercise-a-live-exploration-leg)

### Repeated warehouse flights

The comparison started a fresh PX4 and Gazebo instance for each run. Each
series used the low-load camera profile, 0.63 s map publication period
and upper panoramic LiDAR. When the planner had a matching live lease,
the flight check required 60% of the planned displacement, position
error at most 0.10 m, and heading error at most 0.20 rad. It also checked
PX4 Hold, landing and disarm. The planned duration includes stationary
time for Offboard entry and final settling.

| Explorer version | Probe passes | Median planned duration | Median map-to-goal delay |
| --- | ---: | ---: | ---: |
| Before heading costs | 4 / 4 | 11.81 s | 246.24 ms on 106 revisions |
| Heading costs | 3 / 4 | 10.48 s | 260.92 ms on 90 revisions |
| Heading costs, cached frontiers and map-triggered checks | 4 / 4 | 8.99 s | 76.75 ms on 76 revisions |

The map-to-goal delay uses a single recorder's receipt timestamps for
the mapper diagnostic and the first goal on the matching revision
during active navigation. These are short, simulated warehouse legs.

The heading-aware explorer prefers cheaper turns when visibility and
clearance allow a choice. On one heading-aware run, the separate ROS
recorder saw the explorer acknowledge arrival 0.7 ms before the adapter
reported inhibition. The probe received the two reports in the opposite
order. The probe now waits for the mission acknowledgment if it has
already sent measured arrival. Its pass criteria still require that
acknowledgment, PX4 Hold, landing and disarm. With this fix the repeat
runner passed two more independent warehouse flights. Their measured
position errors were 0.098 and 0.095 m, with heading errors of 0.073 and
0.194 rad.

The explorer also caches frontier groups for a single occupancy snapshot.
On 30 recorded warehouse maps, the median first search fell from 64.381
to 41.398 ms. A second search on the same snapshot fell from 63.859 to
3.424 ms. Every replayed search produced the same frontier groups,
observation pose and geometric preview. The active bounded-leg check
now also runs when a fresh map arrives, so it can publish the selected
pose for the new revision while the next periodic tick is pending.
[Repeat the warehouse series](../simulation/README.md#repeat-warehouse-checks)

### Sensor-detected obstacle in PX4 SITL

The `live-obstacle` probe started an explorer-selected leg on a live
warehouse map. After PX4 confirmed Offboard and the adapter emitted five
setpoints, the fixture spawned a static 0.18 × 0.18 × 0.48 m box near the
planned endpoint. The box sat beside the centerline and inside the padded
swept envelope. Gazebo generated the sensor returns and the ordinary ROS
mapper detected the change. [Gazebo entity creation](https://gazebosim.org/api/sim/8/entity_creation.html)

With the updated explorer, two fresh compact-RGB runs both rejected the
occupied sweep and confirmed PX4 Hold, landing and disarm. The intervals
from the spawn request to inhibition were 371.61 and 1,901.73 ms. These
intervals include Gazebo, sensor and map propagation. The map revision
timestamps show that the occupied maps were published 0.64 and 1.95 s
after their respective reference maps.
[Repeat the obstacle check](../simulation/README.md#repeat-warehouse-checks)

In the earlier recorded run, voxels `(43, 44, 11)` and `(43, 44, 12)` changed
from free to occupied. The supervisor rejected the stopping envelope at
voxel `(43, 44, 11)`. The adapter emitted six setpoints after the spawn
request while the scene change propagated. The observed interval from
the spawn request to inhibition was **348.88 ms**. The interval from
receipt of the occupied revision's mapper diagnostic to receipt of the
adapter inhibition diagnostic was **27.71 ms**. Setpoints stayed quiet
after confirmed Hold. PX4 landed and disarmed.
[Repeat the sensor-detected obstacle check](../simulation/README.md#verify-hold-after-a-sensor-detected-obstacle)

### Obstacle response by map publication period

The cadence comparison alternated 0.63 s and 0.30 s periods in fresh
compact-RGB warehouse simulations. Both profiles used the same depth and
upper panoramic LiDAR streams and the standard 200 ms navigation lease.
The map period controls how often the mapper integrates a cloud batch
and publishes its next occupancy revision.

| Map period | Passed checks | Spawn to occupied map on passes | Occupied map to inhibition on passes |
| --- | ---: | ---: | ---: |
| 0.63 s | 2 / 3 | 374.38 and 693.99 ms | 16.86 and 19.80 ms |
| 0.30 s | 0 / 3 | — | — |

At 0.30 s, all three trials timed out before the selected goal and candidate
had matching authorization on two map revisions. PX4 remained in Hold
until the fixture requested landing. At 0.63 s, the third trial observed
an occupied map and returned to Hold, but the fixture did not receive a
matching occupied-voxel rejection from the supervisor. It recorded a
failure and PX4 landed and disarmed.

After the explorer began checking selected bounded goals on map receipt,
another three 0.30 s attempts stopped before authorization. The
regression test confirmed that an accepted revision refreshes the
selected goal immediately and an occupied route withdraws it before the
next timer tick. The 0.63 s obstacle check passed with the updated
explorer. The occupied map arrived 788.80 ms after the spawn request,
and inhibition followed 20.07 ms later. PX4 confirmed Hold, landed and
disarmed. A separate low-load 0.63 s arrival check passed with 0.100 m
position error and 0.025 rad heading error, followed by confirmed Hold,
landing and disarm. The repeat runner defaults to 0.63 s.

The intervals are measured at the receiving test node and include
transport and callback scheduling.
[Repeat with a specified period](../simulation/README.md#repeat-warehouse-checks)

## Live depth coverage in PX4 SITL

On 2026-12-02, `live-envelope` used the ordinary Gazebo camera and mapper
with the X500 airborne in PX4 Hold. Both scenarios evaluated the complete
envelope for a 0.30 m approach across 12 fresh depth revisions.

| Scenario | Approach results | Observed free at Hover | Unknown at Hover |
| --- | --- | ---: | ---: |
| Open forest | 12 unknown | 23–24 of 80 | 56–57 of 80 |
| Warehouse | 12 unknown | 24–28 of 80 | 52–56 of 80 |

Both runs withheld follow permission, remained in Hold, then landed and
disarmed. The forward depth map observed substantial space away from the
vehicle while much of the immediate flight envelope stayed unknown.

The opt-in LiDAR comparison used the same camera and safety graph and
reported the actual sensor contributors for each revision. These figures
are snapshots from separate simulator runs. Hover drift can change which
voxel boundaries the vehicle envelope intersects.

| Scenario | Mapper inputs | Revisions with both sensors | Latest observed voxels | Unknown approaches | Ray update median / maximum |
| --- | --- | ---: | ---: | ---: | ---: |
| Open forest | Depth | 0 of 12 | 4,231 | 12 of 12 | 4.878 / 13.301 ms |
| Open forest | Depth and LiDAR | 9 of 12 | 6,790 | 12 of 12 | 5.035 / 18.344 ms |
| Warehouse | Depth | 0 of 12 | 8,421 | 12 of 12 | 8.363 / 15.837 ms |
| Warehouse | Depth and LiDAR | 5 of 12 | 8,957 | 12 of 12 | 10.490 / 26.932 ms |

Both LiDAR runs withheld follow permission, remained in Hold throughout
the probe, then landed and disarmed. The warehouse needed a longer
wall-clock wait for the same airborne altitude and velocity criteria.
The comparison used the C++ voxel integration prior to the occupied-hit
deduplication optimization.

The synthetic ROS fault fixture tested missing acquisition-time LiDAR TF,
wrong frame, stale samples, invalid XYZ and maximum-range returns. Those
inputs left the map unchanged. Fresh depth still updated with an invalid
LiDAR scan. A recovered LiDAR return mapped with depth absent, from its
own translated origin, and left the cells beyond the hit unknown.
[Repeat the live depth coverage check](../simulation/README.md#measure-the-live-follow-envelope)

## Panoramic LiDAR coverage by direction

On 2026-12-03, the X500 collected 12 airborne map revisions per run in
PX4 Hold, with the live depth camera and LiDAR enabled. The probe counted
hover voxels in six sectors and evaluated the full vehicle envelope on a
0.30 m approach. Sector counts are observations across revisions, so
repeated voxels contribute to each applicable revision. The hover poses
and grid intersections varied between runs.

| Scene | LiDAR scan | Rear observations free | Above observations unknown | Approach results |
| --- | --- | ---: | ---: | --- |
| Open forest | Forward | 0 of 120 | 216 of 240 | 12 unknown |
| Open forest | Panoramic | 226 of 312 | 192 of 240 | 12 occupied |
| Open forest | Panoramic upper | 108 of 120 | 175 of 240 | 12 unknown |
| Warehouse | Forward | 0 of 72 | 168 of 240 | 12 unknown |
| Warehouse | Panoramic | 144 of 168 | 0 of 240 | 12 occupied |
| Warehouse | Panoramic upper | 147 of 147 | 0 of 240 | 12 clear |

The panoramic open-forest run received up to 593 valid rear returns per
scan. Its side sectors gained free coverage and its hover envelope
contained occupied cells alongside the remaining unknown space. The
clearance result gives occupied voxels priority when both states occur
in the swept volume. A repeat in the open forest again had 12 occupied
approaches and recorded up to 166 downward returns within 0.65 m. The
upper profile recorded zero such returns and zero occupied hover
observations in the same scene. Most of the overhead sector remained
unknown.

The panoramic warehouse run observed every hover voxel, including the
space above. It recorded 68 free and 12 occupied voxels per revision.
The sensor saw up to 167 downward returns within 0.65 m during hover
near the center of the empty aisle. That range at the measured altitude
is consistent with returns from the X500's own geometry.

The upper profile had zero downward returns within 0.65 m and every
hover voxel in the warehouse was observed free. All 12 approaches passed
the swept-volume geometry check. The ROS safety supervisor issued zero
positive motion permissions during those samples, and PX4 remained in
Hold. The vehicle then landed and the probe confirmed disarm.

A repeat also found 12 clear approaches and zero motion permissions.
Across the 12 map samples, the follower reported a stale or future-dated
track six times, an unavailable track five times and a ready goal once.
The planner waited for a goal ten times and for a goal on the latest map
revision twice. Safety reported the withdrawn candidate and an emergency
from an expired vehicle link while armed.

The probe then timestamped each generated track with its acquired
odometry pose and ran Compose in follow mode so the independent
explorer was idle. In that run, all 12 approaches stayed geometrically
clear and the follower reported a ready goal in four samples. The
planner still reported waiting for a goal in all 12 samples, and the
supervisor again recorded an expired link while armed and granted zero
trajectory revisions. PX4 landed and the probe confirmed disarm. The
changes were exercised together in one run.

In the first full panoramic warehouse run, PX4 also logged disarm after
landing. The probe did not receive ROS status confirmation within 60
seconds. The live probe now waits up to 120 seconds for that confirmation.
The default forward profile produced byte-identical SDF for all eight
checked-in layouts.
[Repeat the panoramic scan comparison](../simulation/README.md#compare-forward-and-panoramic-lidar)

### Map recording for the README

The warehouse rerecording on 2026-12-03 captured 87 successive
`/forestpilot/mapping/occupancy` revisions across 21.23 seconds of simulation
time. It used the `panoramic-upper` LiDAR profile and live depth data. The
README animation shows 36 frames from that capture, with a 3D cutaway and a
horizontal section at 2.6 m in `odom`. The white marker follows the latest
normalized odometry pose. The timing is shortened for the replay.

The same PX4 SITL run sampled 12 airborne approaches and reported 12
geometrically clear corridors, zero positive motion permissions and zero
Offboard setpoints. Its last sampled envelope map had 18,152 observed
voxels. PX4 landed and the probe confirmed disarm.

A separate clean ROS 2 Jazzy build on the same date built all 12
packages and passed 64 tests. The ROS launch, live Gazebo bridge and PX4
DDS smoke checks also passed.
[Watch the map recording](../README.md#live-map-from-px4-sitl)

### Onboard camera recording for the README

The warehouse coverage probe on 2026-12-03 recorded 69 RGB
camera samples across 21.47 seconds of simulation time. Each sample
contains the capture time in `oakd_optical_frame` and the latest odometry
altitude. The video uses a fixed exposure adjustment and resamples the
recorded timestamps to 15 frames per second. The README preview shortens
the replay. In the same run the geometry check found 12 clear approaches
in 12 samples, safety granted zero permissions, and PX4 landed and disarmed.
[Watch the onboard recording](../README.md#onboard-camera-replay)

## Planner dispatch on matching live inputs

The warehouse comparison on 2026-12-03 used the same depth and
`panoramic-upper` LiDAR sources, with the X500 in PX4 Hold. The probe
measured steady-clock time between receiving the first selected goal
and first timed candidate for the same sampled map revision. The table
includes pairs that reached the observer in that order. This measures
ROS delivery and planner dispatch to the observer.

| Planner dispatch | Matched revisions | Median goal to candidate | Maximum | Positive permissions |
| --- | ---: | ---: | ---: | ---: |
| Periodic update | 10 of 12 | 30.052 ms | 87.745 ms | 0 |
| Matching input with interval limit | 11 of 12 | 2.824 ms | 36.833 ms | 0 |

Both runs measured 12 clear approaches out of 12. The supervisor most
often reported waiting for independent clearance. The final run also
observed recovery pending. Both probes kept PX4 in Hold during sampling
and produced zero Offboard setpoints. PX4 landed and disarmed after
each probe.

A separate clean ROS 2 Jazzy workspace built 12 packages and passed 69
tests, including both arrival orders and the dispatch interval limit.
[Repeat the warehouse measurement](../simulation/README.md#compare-forward-and-panoramic-lidar)

The final open-forest revalidation regression used a controlled
occupancy corridor and a selected test track outside the stand-off
distance. The fixture waited for a live permission to match both the
current planner trajectory and its revision. Earlier attempts stopped
before handoff while waiting on a superseded candidate or after losing
permission during priming.

The final run moved 0.39 m across two planner-generated legs and kept
the executing trajectory over two clear map changes. Revalidation took
125.11 ms and 121.20 ms. An obstructed revision stopped the setpoint
stream in 23.49 ms with zero late setpoints. PX4 confirmed Hold, then
landed and disarmed.
[Repeat the controlled revalidation test](../simulation/README.md#verify-map-revalidation-during-follow)
