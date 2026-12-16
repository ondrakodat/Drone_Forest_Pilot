# ForestPilot simulation

The [Vue flight player](../web/README.md) has separate offline forest,
building and obstacle-course models. Use `record_forest_replay.py` to export
trajectories, LiDAR samples, voxel updates and optional computation timings.

## PX4 X500 in a forest

Run these commands from the repository root with an amd64 Linux Docker
engine. They build the Jazzy workspace and start the headless simulator,
Micro XRCE-DDS Agent, Gazebo sensor bridge and ForestPilot monitors. The
containers share a loopback interface and publish no host ports.

```sh
docker build --file scripts/phase1/Dockerfile --tag forestpilot-phase1:local .
docker build --file scripts/phase2/Dockerfile --tag forestpilot-phase2:local .
docker compose -f simulation/compose.yaml up -d
```

`medium` is the default forest. To choose another layout, set
`FOREST_SCENARIO` before running `up -d`. In Bash, use
`export FOREST_SCENARIO=dense`. In PowerShell, use
`$env:FOREST_SCENARIO = 'dense'`. Use `warehouse` for an indoor layout with
walls, a ceiling, shelves and a blocked aisle.
[Forest layouts](../docs/testing/simulation-scenarios.md#forest-layouts) · [Warehouse](../docs/testing/simulation-scenarios.md#indoor-warehouse)

The generated world supplies a 4 ms simulation step and loads the upstream
`x500_depth` model and PX4 airframe 4002. The model defines its own collision,
inertial and rotor geometry. Its opposite motor centres are about 0.492 m
apart. The Oak-D Lite model supplies RGB and depth, and Gazebo publishes
50 Hz ground-truth odometry relative to the spawn pose. [PX4 Gazebo models](https://docs.px4.io/v1.18/en/sim_gazebo_gz/index#running-the-simulation)

| ROS 2 topic | Stream and frame |
| --- | --- |
| `/clock` | Gazebo simulation time |
| `/forestpilot/input/imu` | X500 IMU in `imu_link`, aligned with `base_link` |
| `/forestpilot/input/odometry` | Ground truth in `odom` with child `base_link` |
| `/forestpilot/input/camera/rgb/image_raw` | 1920 × 1080 `rgb8` in the upstream `camera_link` |
| `/forestpilot/input/camera/depth/image_raw` | 640 × 480 `32FC1` in the upstream `camera_link` |
| `/forestpilot/input/camera/rgb/camera_info`, `/forestpilot/input/camera/depth/camera_info` | Intrinsics from the simulated cameras |
| `/forestpilot/input/lidar/points` | Organized returns from the X500's forward-facing 3D LiDAR in `lidar_link` |
| `/fmu/out/vehicle_status_v4` | PX4 `VehicleStatus` over the Micro XRCE-DDS Agent |
| `/forestpilot/vehicle/state` | Normalized connection, arming, failsafe and mode state |

The bridged camera streams preserve the upstream Gazebo frame ID. The camera
processor publishes normalized RGB and depth in `oakd_optical_frame` and
projects depth into `sensors/depth/points`. A static transform places the
optical frame at the shared simulated lens origin relative to `base_link`.
By default the simulated LiDAR scans 181 horizontal directions and 13 vertical
directions at 12 Hz over a 0.2–20 m range. The LiDAR processor publishes
filtered XYZ to `/forestpilot/sensors/points` in `base_link`.
[Sensor frames and mounts](../docs/architecture/coordinate-systems.md)

### Verify the live simulation and restart

```sh
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh python3 /checks/check-vehicle.py connected
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh python3 /checks/check-sensors.py
docker compose -f simulation/compose.yaml stop sitl
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh python3 /checks/check-vehicle.py disconnected
docker compose -f simulation/compose.yaml start sitl
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh python3 /checks/check-vehicle.py connected
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh python3 /checks/check-sensors.py
docker compose -f simulation/compose.yaml down
```

Use the same `exec` prefix to run `ros2 topic list -t` in the ROS container.
Inspect startup failures with `docker compose -f simulation/compose.yaml logs`.

### Verify normalized camera and LiDAR data

Run the check with the forest stack up. It verifies the normalized streams,
depth calibration and the time and frame alignment with IMU samples.

```sh
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh python3 /perception-checks/check-perception.py live
```

After running the live check, stop only `sitl` and run the same check with
`unavailable`. Start `sitl` again and rerun `live` to verify recovery.

## ROS 2 core in Gazebo

After building and sourcing the ROS 2 workspace, run the following in
separate terminals with the same ROS domain and namespace.

```bash
ros2 launch forestpilot_simulation core_world.launch.py
ros2 launch forestpilot_bringup core.launch.py profile:=simulation
```

The headless `forestpilot_core` world starts a stationary sensor rig with a
50 Hz IMU and 3D ground-truth odometry. Gazebo Harmonic supplies the clock
and samples, and `ros_gz_bridge` sends them to the ROS monitors. The rig
exercises the sensor and localization interfaces in a reproducible world.

```bash
ros2 topic list -t
ros2 topic echo --once /forestpilot/safety/status forestpilot_interfaces/msg/SafetyStatus
```

## View localization in RViz2

On an Ubuntu desktop with ROS 2 Jazzy and RViz2, source the workspace and
run these commands in separate terminals on the same ROS domain. Reuse an
already running compatible `/clock` and odometry source if available.

```bash
ros2 launch forestpilot_simulation core_world.launch.py
ros2 launch forestpilot_bringup core.launch.py profile:=simulation
ros2 launch forestpilot_bringup localization_view.launch.py
```

The view shows the accepted vehicle pose as an arrow and the current frame
axes in `odom`. The launch accepts `namespace`, `fixed_frame` and `use_sim_time`.
Choose the same namespace and clock as the localization provider. Check
`health/localization` for validity and the last accepted acquisition stamp.
[Localization interfaces](../docs/architecture/data-flow.md#sensor-and-localization-interfaces)

For the headless forest stack, run the live localization check in its ROS
container. It compares the values and acquisition stamps of Gazebo odometry,
the validated pose and dynamic TF and resolves the sensor mounts from `odom`.

```sh
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh python3 /localization-checks/check-localization.py live
```

Stop `sitl` while keeping the ROS service running and use the same check
with `stale` to observe expiry. Start `sitl` again and rerun `live` to verify
recovery. [Stop and restart commands](#verify-the-live-simulation-and-restart)

## Verify and view the 3D occupancy map

The forest Compose stack enables the mapper by default. Run the live check
in its ROS container to inspect observed voxel counts, processing latency,
update frequency and memory.

```sh
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh python3 /mapping-checks/check-mapping.py live --samples 24 --require-free
```

For a repeatable comparison, source the ROS 2 workspace and replay the
deterministic depth workload with the live simulation stopped. Compare the
digest as well as the per-update median and p95.

```bash
python3 scripts/phase5/benchmark-voxel-rays.py
python3 scripts/phase5/benchmark-voxel-rays.py --with-lidar
```

[Recorded replay and live timings](../docs/development-environment.md#voxel-ray-traversal-timing)

To measure the receiving side, replay a deserialized occupancy message.
The benchmark reports snapshot construction, retained Python memory and
swept-volume query time. Its digest includes ordered cell states and the
clearance outcomes.

```bash
python3 scripts/phase5/benchmark-occupancy-snapshot.py --voxels 1600
python3 scripts/phase5/benchmark-occupancy-snapshot.py
```

[Snapshot consumer results](../docs/development-environment.md#occupancy-snapshot-consumption)

To measure publication separately, run the map benchmark in the same ROS
environment. It reports construction and serialization times for all three
outputs, plus a digest of their decoded fields.

```bash
python3 scripts/phase5/benchmark-map-publication.py
python3 scripts/phase5/benchmark-map-publication.py --voxels 13800
```

[Recorded publication timings](../docs/development-environment.md#occupancy-publication-timing)

Run the DDS delivery fixture on a separate local ROS graph with wall time.
Start the mapper in one sourced terminal and the fixture in another.

```bash
ros2 run forestpilot_mapping occupancy_mapper --ros-args -r __ns:=/forestpilot -p depth_frame:=probe_optical
```

```bash
python3 scripts/phase5/benchmark-map-delivery.py
```

[Native transport and delivery results](../docs/development-environment.md#native-occupancy-transport)

The mapper defaults to 0.4 m voxels in `odom` over a 36 × 36 × 10 m volume.
For native ROS bringup, pass `perception:=true mapping:=true` to the core
launch when using a compatible depth source. Override the `occupancy_mapper`
parameters in the selected ROS profile to change geometry or update rate.
Pass `mapping_lidar_frame:=lidar_link` to integrate optional LiDAR returns
from `/forestpilot/input/lidar/points` at their acquisition poses. Use the
sensor's calibrated frame and match the mapper's `min_lidar_range_m` and
`max_lidar_range_m` to its physical range. `max_lidar_free_rays` limits the
ray traversal budget per update.
[Mapping frame and update rules](../docs/decisions/ADR-003-mapping-approach.md)

On a desktop on the same ROS graph as the mapper, open RViz in mapping mode.
The dedicated view shows 3D free and occupied voxels, map bounds, vehicle
pose and frame axes. Enable **Depth returns** for the measured points or
**Horizontal slice** to see unobserved (gray), free (white) and occupied
(black) cells in the selected layer.

```bash
ros2 launch forestpilot_bringup localization_view.launch.py view:=mapping
```

## Verify trajectory clearance

The forest Compose stack enables `safety/check_clearance`. Its live check
constructs a path through an occupied voxel in the current Gazebo map and
verifies that the service returns `OCCUPIED` for that revision.

```sh
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh python3 /clearance-checks/check-clearance.py live
```

For native bringup, pass `clearance:=true` to the core launch on the same
ROS graph as the mapper. The service uses the candidate's map frame, map
revision, times and ordered points. It reports the reason on
`safety/clearance/diagnostics`. [Envelope and service contract](../docs/decisions/ADR-005-swept-voxel-clearance.md)

Run the controlled check in an isolated ROS domain with the workspace sourced.
Start the service and run the probe in separate terminals.

```bash
ros2 run forestpilot_safety clearance_server --ros-args -r __ns:=/forestpilot -p use_sim_time:=true
python3 scripts/phase6/check-clearance.py fixture
```

## Verify frontier exploration

The forest stack starts with the exploration mission idle. Its live probe
starts the mission, reports its decision against the current map and aborts
cleanly. Stationary cameras may leave part of the starting vehicle envelope
unknown, in which case the mission reports that it lacks a safe connection.

```sh
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh python3 /exploration-checks/check-exploration.py live
```

For native bringup, pass `exploration:=true` to the core launch. In the
mapping RViz view, enable **Frontier groups** for detected boundaries and
the observation arrow. Enable **Preview route** for the selected geometry.
[Mission commands and viewpoint selection](../docs/decisions/ADR-006-frontier-observation-poses.md)

The controlled check uses a synthetic map with a connected corridor and an
isolated frontier group. Run these commands in separate terminals in an
isolated ROS domain with the workspace sourced.

```bash
ros2 run forestpilot_exploration frontier_explorer --ros-args -r __ns:=/forestpilot -p use_sim_time:=true -p sensor_range_m:=4.0 -p sensor_offset_m:='[0.0,0.0,0.0]' -p max_age_sec:=4.0 -p stagnation_sec:=2.2 -p update_period_sec:=0.1
ros2 run forestpilot_safety clearance_server --ros-args -r __ns:=/forestpilot -p use_sim_time:=true -p max_map_age_sec:=4.0
python3 scripts/phase7/check-exploration.py fixture
```

## Follow a selected track

Set `FORESTPILOT_FOLLOW_TARGET_ID` to a positive integer before starting
Compose. The default `0` selects frontier exploration. For a native launch,
pass `follow_target_id:=7` to `core.launch.py` and enable the perception and
mapping nodes or supply their ROS outputs from an existing stack. The follow
launch starts the planner, independent clearance service and navigation
supervisor. The simulator command adapter has its own opt-in.

The track provider publishes `forestpilot_interfaces/msg/TrackedTarget` on
`/forestpilot/follow/track` using reliable QoS. Supply the selected ID, a
finite position in `odom` or the configured navigation frame, and the
original acquisition stamp on the mapper's ROS clock. Publish updates before
the default 350 ms expiry. A selected sample with `valid: false` withdraws
the goal. This input represents a chosen person, vehicle or other object
in the same way. An external tracker supplies the association and position.

The follower proposes direct goals at the current altitude with a default
3 m horizontal stand-off and approach steps of at most 1 m. It withdraws the
goal when data expire, the target reaches stand-off, or the swept envelope
intersects unknown or occupied space. The planner and safety supervisor
check each candidate against the current map. Predicting where a moving
object will be during the maneuver requires dynamic obstacle avoidance.

The isolated ROS fixture verified candidate admission for the selected moving
track and withdrawal after invalid or missing track data. It also checked a
blocked approach and a target inside stand-off. A separate disarmed Gazebo run
verified warehouse mapping and independent collision rejection.
[Controlled follow fixture](../scripts/phase7/check-follow.py) · [Follow leg in PX4 SITL](#verify-a-follow-leg-in-px4-sitl)

Inspect the latest follow decision and the selected ID on the retained
`follow/diagnostics` topic. It reports stale inputs, unknown or occupied
approaches, stand-off and ready goals.

```bash
ros2 topic echo --once --qos-durability transient_local /forestpilot/follow/diagnostics
```

## Verify path planning

The forest Compose setup starts the planner alongside mapping, clearance and
exploration. For native bringup, pass `planning:=true` to the core launch
with those inputs. The planner publishes a route on
`/forestpilot/planning/global_path`, a timed local proposal on
`/forestpilot/planning/candidate` and the reason for the current state on
`/forestpilot/planning/status`.

```bash
ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable /forestpilot/planning/status
```

In a separate ROS domain with the workspace sourced, run these commands
in three terminals. The controlled map exercises both a successful
vertical detour and cases where an existing proposal must be withdrawn.

```bash
ros2 run forestpilot_planning path_planner --ros-args -r __ns:=/forestpilot -p use_sim_time:=true
ros2 run forestpilot_safety clearance_server --ros-args -r __ns:=/forestpilot -p use_sim_time:=true
python3 scripts/phase8/check-planning.py
```

[Route, timing and clearance design](../docs/decisions/ADR-007-path-planning.md)

## Verify navigation safety

Compose enables the navigation supervisor. Use a separate ROS domain with
the workspace sourced for the controlled test. Run each line in its own
terminal.

```bash
ros2 run forestpilot_safety safety_supervisor --ros-args -r __ns:=/forestpilot -p use_sim_time:=true -p enforce_navigation:=true -p max_map_age_sec:=2.0 -p max_candidate_age_sec:=0.85 -p response_timeout_sec:=0.65
ros2 run forestpilot_safety clearance_server --ros-args -r __ns:=/forestpilot -p use_sim_time:=true -p max_map_age_sec:=2.0
python3 scripts/phase9/check-safety.py fixture
```

In another isolated run, start just the supervisor and run the script with
`no-clearance` to verify that independent clearance is mandatory. With a
running forest simulation, check the connected and expired telemetry states
of the disarmed X500.

```sh
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh python3 /safety-checks/check-safety.py connected
docker compose -f simulation/compose.yaml stop sitl
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh python3 /safety-checks/check-safety.py disconnected
```

[Navigation supervision design](../docs/decisions/ADR-008-navigation-supervision.md)

## Verify the PX4 SITL command path

Start a fresh isolated Compose instance with `FOREST_SCENARIO=open` and
leave `FORESTPILOT_SITL_OFFBOARD` at its default value of `0`. Set the
environment variable before `up` in Bash or PowerShell. Use the rebuilt
simulation image from the [quick start](../README.md#quick-start).

```bash
FOREST_SCENARIO=open docker compose -f simulation/compose.yaml up -d
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh bash /control-checks/sitl-control-check.sh
docker compose -f simulation/compose.yaml down
```

In PowerShell, use `$env:FOREST_SCENARIO = 'open'` before the `up` command.
The fixture emits a loopback ground-station heartbeat, uses stock SITL
arming and takeoff, and supplies a fixed synthetic corridor to its own
safety supervisor. It uses live Gazebo odometry and the actual PX4 command
service. The verification namespace gives its fixed map and trajectory
enough time to run at a low simulation real-time factor. It checks
matching permission, timed position output and Hold
after revocation. Repeat the commands with a fresh Compose instance and
pass `link-loss` to `sitl-control-check.sh` to verify PX4's response to
a stopped external control stream.

The motion check prints a `TIMING` row with the observed setpoint count,
p99 and maximum interarrival gap, elapsed time from candidate withdrawal
to the adapter's diagnostic, and count of messages observed after the
withdrawal. It also checks for quiet output after Hold confirmation.

To start the normal command adapter with the forest stack, set
`FORESTPILOT_SITL_OFFBOARD=1` before Compose startup. The
`/forestpilot/vehicle/start_offboard` service still requires an armed X500
in airborne Hold and a current safety lease. Diagnostic topic
`/forestpilot/vehicle/offboard/diagnostics` reports acknowledgement and
telemetry confirmation. [SITL Offboard design](../docs/decisions/ADR-009-sitl-offboard.md)

## Verify a follow leg in PX4 SITL

Start a fresh isolated Compose instance in the `open` layout with the
normal command adapter disabled, as in the command-path check. Use the
`follow` argument to exercise a short approach from a generated track.

```bash
FOREST_SCENARIO=open docker compose -f simulation/compose.yaml up -d
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh bash /control-checks/sitl-control-check.sh follow
docker compose -f simulation/compose.yaml down
```

The fixture takes off, establishes Hold and sends a selected track that
moves beyond the stand-off distance. The regular follower and planner
generate the approach from live odometry and a fixed synthetic corridor.
The fixture adds stationary time for Offboard entry and settles at the
final pose. The independent supervisor must clear and admit that timed leg
before it reaches the C++ adapter.

After measuring actual position change in Gazebo, the fixture stops track
updates and forwards the follower's withdrawal to the execution graph. It
requires the adapter to inhibit after that withdrawal, PX4 to confirm Hold,
and the setpoint stream to stay quiet. The fixture then lands and disarms.
[Verification results](../docs/development-environment.md#selected-target-follow-in-px4-sitl)

## Verify trajectory handoff in PX4 SITL

Start a fresh isolated Compose instance in the `open` layout with the
normal command adapter disabled. Run the `handoff` test to verify two
overlapping execution windows on one fixed corridor revision.

```bash
FOREST_SCENARIO=open docker compose -f simulation/compose.yaml up -d
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh bash /control-checks/sitl-control-check.sh handoff
docker compose -f simulation/compose.yaml down
```

The test rejects a discontinuous proposal while the current lease remains
in effect. It then independently clears a continuous successor, verifies
that PX4 moves on it without leaving Offboard, and updates the occupancy
revision to exercise revocation, Hold and disarm. The verification graph
supplies successor candidates and enables handoff on the supervisor and
adapter. Ordinary planner launch continues to use its existing goal path.
[Authority handoff design](../docs/decisions/ADR-009-sitl-offboard.md) · [Verification results](../docs/development-environment.md#trajectory-handoff-in-px4-sitl)

## Verify planner-generated follow legs

Start a fresh isolated Compose instance in the `open` layout with the
normal command adapter disabled. Run `planner-follow` to use the real
planner as the trajectory source for both legs.

```bash
FOREST_SCENARIO=open docker compose -f simulation/compose.yaml up -d
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh bash /control-checks/sitl-control-check.sh planner-follow
docker compose -f simulation/compose.yaml down
```

The fixture supplies a selected moving track and a fixed synthetic occupancy
corridor. The planner inserts a stationary window for initial Offboard entry.
During the stationary end of a leg it can propose the next leg while the
current permission is valid. The independent supervisor and adapter apply
the handoff checks. The test observes progress beyond the first endpoint and
then changes the map revision to exercise Hold and disarm.
[Verification results](../docs/development-environment.md#planner-generated-follow-legs-in-px4-sitl)

## Verify map revalidation during follow

Start a fresh isolated Compose instance in the `open` layout with the
normal command adapter disabled. Run `planner-revalidate` to exercise a
changing synthetic map during the real planner-generated follow leg.

```bash
FOREST_SCENARIO=open docker compose -f simulation/compose.yaml up -d
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh bash /control-checks/sitl-control-check.sh planner-revalidate
docker compose -f simulation/compose.yaml down
```

The probe makes two occupancy changes outside the flight envelope. Each
change requires renewed permission for the same trajectory on the new map
revision, confirmation from the adapter and matching planner status. It then
adds an occupied voxel to the trajectory envelope and checks withdrawal, Hold,
landing and disarm. The fixture enables the experimental parameter on all
three nodes and uses a 50 ms supervisor check interval.
[Verification results](../docs/development-environment.md#map-revalidation-in-px4-sitl)

Use `pending-map` in the same isolated `open` scenario to hold a real
successful clearance result until a harmless map change has renewed the
incumbent lease. The fixture then releases the old result and submits a
replacement on the new revision. It checks that the obsolete proposal is
never granted permission or used by the adapter.

Run `priming-map` in a fresh `open` instance to change the map revision
after the adapter accepts an Offboard start request. The test requires an
independently renewed permission while PX4 is still in Hold, verifies that
no trajectory setpoints were emitted in Hold, then verifies movement in
Offboard. The probe adds an occupied voxel at the planned endpoint and
checks that the revision cannot renew permission, setpoints stop and
PX4 confirms Hold, lands and disarms.

Run `pending-offboard-map` in the same isolated `open` scenario to exercise
the other order of confirmation messages. The test forwards the Offboard
command to PX4, holds the successful service reply and waits for Offboard
telemetry. It publishes a harmless revision and requires independently
renewed permission to bind while the reply is held. Motion starts only
after release of the reply.

### Verify missing Offboard acknowledgements

Run `lost-offboard-reply` to hold the first response until after movement
is authorized by a successful reply to the single retry. The probe also
requires the adapter to accept a harmless map revision during the wait.

The adapter schedules its single retry after 500 ms or halfway through
a shorter command deadline, whichever comes first. The retry requires
fresh Offboard telemetry and a valid permission. The
`OFFBOARD_RETRY_TIMING` line reports wall times from the original send
to the observed retry, confirmation, and first setpoint or timeout.

Run `offboard-ack-timeout` in a fresh isolated `open` instance to hold
both the original response and the response to the retry. The probe
requires an acknowledgement timeout, zero trajectory setpoints, a
confirmed Hold or autonomous Land or Return, and eventual disarm.

```bash
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh bash /control-checks/sitl-control-check.sh offboard-ack-timeout
```

In live exploration and course checks, the probe observes ongoing
automatic Land or Return through disarm before reporting a failed flight.

## Exercise a live exploration leg

Run the warehouse probe in a fresh isolated Compose instance with normal
Offboard disabled. The probe starts its own explorer, planner, independent
clearance server, safety supervisor and adapter. The live occupancy map
comes from the warehouse depth camera and upper panoramic LiDAR.

```bash
FOREST_SCENARIO=warehouse FORESTPILOT_MAPPING_LIDAR=1 FORESTPILOT_LIDAR_SCAN=panoramic-upper \
  FORESTPILOT_MAPPING_PERIOD_SEC=0.63 FORESTPILOT_SITL_SENSOR_ONLY=1 FORESTPILOT_SITL_LOW_LOAD=1 \
  docker compose -f simulation/compose.yaml up -d
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh bash /control-checks/sitl-control-check.sh live-explore
docker compose -f simulation/compose.yaml down
```

The sensor-only option leaves the live inputs and map running while the probe
starts its navigation graph in a separate namespace. The low-load profile
runs Gazebo at a target real-time factor of 0.5, sets depth to 320 × 240 and
disables RGB rendering and shadows. LiDAR remains enabled at its configured
scan and update rate. Separate bridges carry clock, IMU and odometry streams
and camera and LiDAR streams. The probe looks for a reachable observation pose within 0.60 m of
travel, an exact permission across two live map revisions and measured
progress to the position and heading. The probe submits `STARTED` after
the adapter accepts priming for the selected goal. It checks for confirmed
Offboard before measuring flight, submits `REACHED` after measured arrival,
and requests a mission pause. This run
uses the standard 200 ms permission lease and 1 s map freshness limit. The
fixture gives the timed candidate a separate 30 s age cap to accommodate
slower headless simulation. The candidate's own execution window still
bounds its permission.
[Recorded behavior](../docs/development-environment.md#live-exploration-in-px4-sitl)

### Benchmark frontier search

With the current ROS workspace built and sourced, compare it with the
frontier search from before the reachability and visibility changes.

```sh
mkdir -p logs
git show 6aa1372:ros2_ws/src/forestpilot_exploration/forestpilot_exploration/frontiers.py > logs/frontiers-baseline.py
python3 scripts/phase7/benchmark-frontiers.py --reference logs/frontiers-baseline.py
```

The benchmark runs four poses on each of three generated 3D maps. It clears
the frontier geometry cache between samples and compares the complete search
outputs. Reachability reuses the known-free overlap with a neighboring
envelope. Viewpoint selection skips centers that cannot beat the retained
scores, and visibility uses the shared native voxel ray traversal.

### Repeat warehouse checks

After building the ROS image and pulling the SITL image as described above,
run the same warehouse check several times from the repository root.

```sh
python scripts/phase10/repeat-warehouse.py logs/warehouse-arrivals --runs 4
python scripts/phase10/repeat-warehouse.py logs/warehouse-obstacles --runs 2 --check live-obstacle
```

Each flight starts with a fresh PX4 and Gazebo instance. The runner saves
the probe and service logs in separate run directories and records their
outcomes in `summary.jsonl`. A failed run contributes to the final count and
the command exits nonzero if any run failed. Use `--image` to select an already
built ROS image and `--mapping-period` to vary the map publication period in
seconds. Choose a new output directory for each series.

### Fly the 30 km/h straight track with a 4 GB budget

Rebuild the phase 2 image with the current PX4 adapter before running this check.
From the repository root, choose a new output directory for each series.

```sh
python scripts/phase10/repeat-warehouse.py logs/speed-track --check course-speed --runs 1
```

The headless test uses Gazebo physics, PX4 SITL, ROS 2 localization, the
clearance service, navigation supervisor and Offboard adapter. Like the prepared
forest courses, it uses a known map without rendering camera or LiDAR data.
The level 100 m track contains no obstacles. This measures straight-line
tracking and timing only. It does not validate live mapping, obstacle avoidance
or physical flight at this speed.

The test allocates 1400 MiB to ROS and 2400 MiB to Gazebo with PX4, a total of
3,984,588,800 bytes with swap disabled. Host OS and Docker VM overhead are
outside these limits. The summary includes both cgroup peaks. Their sum is
an upper bound because the peaks may occur at different times.

After takeoff and priming, the trajectory ramps up for eight seconds, cruises
for four and brakes for eight. The test measures cruise speed from odometry
displacement and timestamps during seconds 8–12. It requires 30 ± 0.5 km/h
and a simulation-to-wall-clock ratio of 0.98–1.02 over the moving leg.
The vehicle must settle within 0.60 m of the goal, return to Hold, land and
disarm. Only this fixture enables acceleration feedforward and uses the
105 m planning horizon, 9 m/s speed limit and 2 m/s² acceleration limit.
It assumes Gazebo's geographic ENU axes, supplies separate PX4 horizontal
controller gains and uses a static map with a 35 s validity window. The
supervisor allows 1.4 m of position error and 1 m/s of velocity error here
and expands the clearance margin from 0.1 to 1.1 m. The adapter checks both
frame alignment and setpoint error against 1.4 m. These settings apply to
the empty test track only.

### Profile the ROS service under resource limits

```sh
python scripts/phase10/repeat-warehouse.py logs/warehouse-ros-budget --check live-explore --runs 3 --ros-cpus 2 --ros-memory-mib 1024
python scripts/phase10/repeat-warehouse.py logs/warehouse-target-1x --check live-explore --runs 2 --ros-cpus 4 --ros-memory-mib 2048 --sim-rate 1.0
```

Use a Docker Linux engine with cgroup v2. `--ros-cpus` sets a CPU time quota
in logical-core equivalents. `--ros-memory-mib` sets a memory limit and
disables swap for the ROS service. Gazebo and PX4 SITL remain in their own
service. When either limit is set, `summary.jsonl` includes the effective
limits, peak cgroup memory, total CPU seconds, CPU quota throttling periods
and out-of-memory kills. `--sim-rate` changes Gazebo's target real-time
factor for `live-explore` while keeping the same sensors and map period.
The runner records the target and the observed rate during the exploration
attempt. The observed rate can differ from the target under load.

For timing each stage of permission renewal, add `--trace-revalidation`.

```sh
python scripts/phase10/repeat-warehouse.py logs/warehouse-lease-timing --check live-explore --runs 2 --ros-cpus 2 --ros-memory-mib 1024 --trace-revalidation
```

Each completed attempt is written to `revalidation-timing.jsonl` in its run
directory. It records map callback entry and decode completion, elapsed
local checks, asynchronous clearance requests and replies, the previous
lease's steady-clock deadline, and the publication of a new grant or denial.
For successful renewals, `adapter_observed_ns` is the probe's receipt time
of the adapter's binding diagnostic. The timestamps share the isolated
container's monotonic clock. Service round trips include executor scheduling
and transport. The trace is opt-in and does not change lease deadlines.

If the planner rejects a trajectory during a map change, the runner also
writes `planner-lease-rejections.jsonl`. Each entry records the planner's
candidate, map and goal revisions, its clocks, and the last permission it
received, including the supervisor's denial reason if present. Compare
`steady_now_ns` with the supervisor trace on the same container clock.

When the planner publishes a withdrawal of a candidate it was tracking,
`planner-withdrawals.jsonl` records its decision reason, candidate and goal
identities, map revisions, input timestamps and last permission.
Compare its trajectory identity and `steady_now_ns` with the adapter
trace to find the withdrawal that inhibited a running session.

When the adapter inhibits a session, `offboard-inhibitions.jsonl` captures
its decision clock, active trajectory and revision, the stored permission,
and any newer map permission awaiting binding. It includes the ROS expiry,
monotonic receipt time and denial detail for each stored message. The event
states whether the planner withdrew the trajectory, the supervisor denied
permission, or a periodic check stopped the session. It also records whether
the candidate was still present and the trajectory covered the current ROS time.
If a renewal was waiting for ROS time to reach its issue timestamp,
the adapter records it in the `early_permission` fields of the same event.

For `live-explore` and `live-obstacle`, the mission transitions in
`check.log` identify which exploration input caused an automatic pause.
The detail distinguishes occupancy, pose, and localization health, and
reports whether an input expired in ROS time or exceeded the local receipt
timeout.

The supervisor's permission denial distinguishes a health report
timestamp ahead of ROS time, expiration on the ROS clock, and a local
receipt timeout. In `offboard-inhibitions.jsonl`, compare
`permission_detail` with the planner's later withdrawal reason.

Use `--ros-cpu-period-us 20000` with `--ros-cpus` to repeat the run with
a 20 ms Linux quota period. The runner sets the quota to preserve the same
average CPU budget and records the effective period in `summary.jsonl`.

### Replay recorded warehouse sensors without Gazebo

Start the low-load warehouse profile with upper panoramic LiDAR and normal
Offboard disabled, as in the live exploration command above. Capture a fresh
takeoff, hover and landing using the existing `live-envelope` probe.

```sh
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh \
  bash /control-checks/record-warehouse-sensors.sh /tmp/forestpilot-sensor-bag
mkdir -p logs
docker compose -f simulation/compose.yaml cp ros:/tmp/forestpilot-sensor-bag logs/warehouse-sensor-bag
docker compose -f simulation/compose.yaml down
```

The MCAP contains the original simulated clock, static transforms, depth
image and intrinsics, LiDAR, IMU, odometry and PX4 state and battery topics.
Recording uses simulation timestamps. Playing at `1.0` schedules the original
simulated intervals against the playback machine's clock. Use the same bag
for each CPU quota.

```sh
docker run --rm --init --network none --cpus 2 --memory 1g --memory-swap 1g \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  --mount "type=bind,source=$PWD/logs/warehouse-sensor-bag,target=/bag,readonly" \
  --mount "type=bind,source=$PWD/scripts/phase10,target=/checks,readonly" \
  --entrypoint bash forestpilot-phase2:local -ec '
    source /opt/ros/jazzy/setup.bash
    source /opt/forestpilot-px4/local_setup.bash
    source /opt/forestpilot/install/local_setup.bash
    status=0
    bash /checks/replay-warehouse-sensors.sh /bag || status=$?
    cat /sys/fs/cgroup/memory.peak /sys/fs/cgroup/cpu.stat /sys/fs/cgroup/memory.events
    exit "$status"
  '
```

The container includes the bag player, camera and LiDAR processing, mapping,
exploration, planning, clearance, safety and the measurement probe. Gazebo,
PX4, and the Offboard adapter stay outside the replay. The JSON shows the
observed simulation-clock to wall-clock ratio, fused map updates, recorded
sensor age at map-diagnostic receipt and wall-clock diagnostic-to-candidate
latency for matching map revisions. The two ROS topics can arrive out of
order. Only nonnegative matched intervals contribute to the latency summary.
The probe also counts goal revisions and exploration status reports to show
whether processing reached goal selection before planning.

### Measure the 100 m speed study

With a warehouse MCAP in `logs/warehouse-sensor-bag`, run these commands from the
repository root in PowerShell. The study uses the local image that supplied the
packaged measurement. It needs the built ROS workspace, MCAP player and native
voxel extension in that image.

```powershell
$root = (Get-Location).Path
$image = 'forestpilot-frontier-bounded-shortcuts:local'
docker run --rm --init --network none --cpus 4 --memory 1g --memory-swap 1g `
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST `
  --mount "type=bind,source=$root/logs/warehouse-sensor-bag,target=/bag,readonly" `
  --mount "type=bind,source=$root/scripts/phase10,target=/checks,readonly" `
  --mount "type=bind,source=$root/scripts/phase5,target=/benchmarks,readonly" `
  --entrypoint bash $image -c 'set -e; source /opt/ros/jazzy/setup.bash; source /opt/forestpilot-px4/local_setup.bash; source /opt/forestpilot/install/local_setup.bash; ros2 bag info /bag; bash /checks/replay-warehouse-sensors.sh /bag; python3 /benchmarks/benchmark-voxel-rays.py --with-lidar --updates 80' 2>&1 |
  Tee-Object -FilePath 'logs/100m-ros-sensor-replay.log'
if ($LASTEXITCODE -ne 0) { throw 'Sensor replay failed' }

docker run --rm --init --network none --cpus 4 --memory 1g --memory-swap 1g `
  --mount "type=bind,source=$root/simulation,target=/simulation,readonly" `
  --mount "type=bind,source=$root/ros2_ws/src/forestpilot_planning,target=/planner,readonly" `
  --mount "type=bind,source=$root/ros2_ws/src/forestpilot_bringup/config,target=/config,readonly" `
  --mount "type=bind,source=$root/logs,target=/logs,readonly" `
  --mount "type=bind,source=$root/web/public/recordings,target=/out" `
  --entrypoint bash $image -c 'set -e; source /opt/ros/jazzy/setup.bash; source /opt/forestpilot-px4/local_setup.bash; source /opt/forestpilot/install/local_setup.bash; PYTHONPATH=/planner:$PYTHONPATH python3 /simulation/benchmark_speed_replay.py --ros-log /logs/100m-ros-sensor-replay.log --config /config/simulation.yaml --output /out'
```

The report records the measured input and map rates, the motion limit check and
the tested 100 m course. The delay budget adds a full mapping period to the
measured p95 map input age and p95 diagnostic-to-candidate delay. For each of
12 offsets of the LiDAR clock, a forward ray detects each of the three barriers.
Idealized probes check the center and both envelope edges of a candidate passing
lane. The model starts the planner's lateral rest-to-rest profile once a lane
has been confirmed and the delay has elapsed. The forward speed stays fixed
during the lateral move. The planner's braking profile handles the end wall.

The two exported replays show the worst offset at the fastest passing speed
tested and at the adjacent failing speed. A failed replay ends when the vehicle
can no longer meet clearance or stopping criteria. The playback samples the
trajectory at 12 Hz and includes the event poses. The exporter verifies the
passing replay against the expanded solid boxes along every displayed line
segment. For physical-flight evidence, use the
[hardware requirements](../docs/hardware/hardware-requirements.md).

## Fly the prepared test course

Build the ROS image and pull the PX4 SITL image as described above, then
start the test series from the repository root.

```sh
python scripts/phase10/repeat-warehouse.py logs/prepared-course --check course --runs 2
```

Each repetition runs `course-climb`, `course-descend`, `course-under`,
`course-blocked` and `course-chain` in separate, fresh instances. Select one
of these names to run a single case. The earlier `course-east` and
`course-west` checks are available individually. The runner writes individual
logs and a JSONL summary.

The course uses the `flight_course` world. Gazebo and the test runner load
the same layout file. The fixture voxelizes its axis-aligned walls,
floor obstacles and suspended beam at 0.20 m resolution before takeoff.
This scenario starts the localization and vehicle state feeds with camera
rendering, LiDAR and live mapping disabled. The fixture publishes the
prepared map on the verification graph just before it submits the candidate.

The climb and descent each command 0.16 m on X, 0.10 m on Y and 0.23 m
on Z in their respective directions. The low north route descends
0.14 m and requires measured entry into the footprint of the beam.
The upper path shares its horizontal endpoint and targets Z = 3.30 m.
In the blocked case, the independent clearance service must clear the
lower path from the same measured start and reject the upper path.
The upper path also requires a matching supervisor rejection,
confirmed Hold and zero Offboard setpoints.

Each flown case requires a matching motion lease, confirmed Offboard,
measured progress on each commanded axis and odometry within 0.08 m of the
endpoint. It then requires confirmed Hold, landing and disarm.
[Course layout](scenarios/flight_course.json)

| Case | Repeat series | Measured result |
| --- | ---: | --- |
| Diagonal climb | 2 / 2 | Measured altitude gain of 0.209–0.231 m with motion in X and Y |
| Diagonal descent | 2 / 2 | Measured altitude loss of 0.162–0.190 m with motion in X and Y |
| Under the beam | 2 / 2 | Measured altitude loss of 0.089–0.092 m and entry into the footprint of the beam |
| Higher north approach | 2 / 2 | Clearance approved the lower path from the same start and rejected the upper path. PX4 stayed in Hold with zero trajectory setpoints. |

PX4 landed and disarmed on all eight runs in the four-case repeat series. In the
initial series, one attempt under the beam lost motion permission at entry
to Offboard, for a result of 7 / 8. The repeat series used the course's
50 ms safety check period with a 200 ms motion lease.

### Fly linked 3D legs

`course-chain` follows a four-leg, 1.36 m route around the test hall's start
area. It climbs, descends and climbs again while moving in X and Y.
Each leg settles before the fixture requests the next trajectory. The
supervisor checks each successor against the same prepared map, and the
adapter must bind its matching lease and stay in confirmed PX4 Offboard.
The test inserts a discontinuous 0.20 m altitude jump at the first
checkpoint and requires the incumbent to retain its permission.

The chain requires measured progress along every leg. It checks a minimum
vertical movement of 0.04 m in the commanded direction against the
previous observed checkpoint and a 0.14 m position tolerance. The
runner saves the planned waypoints, the measured XYZ trace and proposal-to-
activation times in `course-trace.json` in each chain run directory. Each
odometry sample pairs elapsed simulation nanoseconds with an XYZ position
in metres. Each successful run concludes in confirmed Hold, landing and disarm.

All three runs of the wider-spaced route passed. The measured net
displacement was 0.956–1.011 m, checkpoint errors were 0.028–0.140 m and
the nine handoffs activated 67.13–138.37 ms after proposal. Every run
rejected the altitude jump while retaining the incumbent lease. Earlier
trials with a 0.09 m commanded descent sometimes measured under 0.02 m
of downward progress. The updated route commands altitude changes of
0.20–0.25 m per leg.
[Watch the measured path](../README.md#four-linked-3d-legs)

## Fly the prepared forest routes

```sh
python scripts/phase10/repeat-warehouse.py logs/prepared-forest --check forest --runs 1
```

The runner starts fresh instances of `forest_slalom` and
`forest_switchback`. Use `--check forest-slalom` or
`--check forest-switchback` to select one. The layouts contain trunks,
angled branches and low obstacles. Gazebo and the conservative voxel map
use the same tree geometry. The maps are prepared before takeoff.

The six-leg courses are 11.08 m and 11.05 m long. They change heading and
altitude and confirm Hold at each checkpoint. Every leg starts with
fresh local frame alignment and an independent clearance on the prepared
map. The adapter finishes any outstanding Hold command before the next
leg is prepared. The probe requires at least 10 m between measured
checkpoints, a checkpoint position error at most
0.30 m and a heading error at most 0.22 rad. Its recorded odometry also
has to show progress in the commanded vertical direction on each leg.
The test ends with PX4 Hold, landing and disarm. The report and XYZ
trace are saved in `course-trace.json`.
[Forest geometry and routes](scenarios/prepared_forest.json)

The offline clearance replay evaluated 27 possible starts for each map
with an additional 0.30 m clearance margin. All 54 planned routes cleared
their modeled tree and rock geometry.

| Course | Checkpoints reached | Distance between measured checkpoints | Largest measured turn | Largest checkpoint position error |
| --- | ---: | ---: | ---: | ---: |
| Forest slalom | 6 / 6 | 11.846 m | 59.7° | 0.233 m |
| Forest switchback | 6 / 6 | 10.729 m | 68.4° | 0.222 m |

Both runs ended in PX4 Hold, landing and disarm. The paired run took
124.33 s for the slalom and 109.01 s for the switchback, including
startup, takeoff, the checkpoint stops and teardown.

## Verify Hold after a sensor-detected obstacle

Start a fresh warehouse instance with the same map and graph options
as the live exploration leg. For the recorded obstacle profile, set
`FORESTPILOT_SITL_COMPACT_RGB=1` in place of `FORESTPILOT_SITL_LOW_LOAD=1`.
This preserves the original depth and LiDAR settings and renders RGB at
640 × 360 and 15 Hz. Run the separate obstacle probe in place of
`live-explore`.

```bash
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh bash /control-checks/sitl-control-check.sh live-obstacle
```

Once PX4 is in confirmed Offboard, the probe inserts a box using the Gazebo
spawn service. It requires live camera and LiDAR mapping to mark previously
free voxels occupied inside the flight envelope, a matching rejection
from the supervisor, and confirmed Hold, landing and disarm. The obstacle
probe publishes only the Gazebo scene change. The normal sensors and
mapper produce the new occupancy revision. The probe records elapsed time
from the spawn request to the Gazebo reply, the first occupied map and adapter
inhibition, then the interval from inhibition to confirmed Hold. These are
receipt timestamps from one subscriber. Separate ROS topics can arrive in a
different order, so a short map-to-inhibition interval can be negative.
After a successful spawn request, the runner records the stages observed even
if a later check fails. Stages that were never observed are recorded as
`null`.
[Recorded obstacle response](../docs/development-environment.md#sensor-detected-obstacle-in-px4-sitl)

## Measure the live follow envelope

Use `live-envelope` in a fresh `open` or `warehouse` Compose instance with
normal Offboard disabled. This probe uses the live occupancy map with airborne
PX4 Hold, a generated selected track, and a 0.30 m proposed approach. It
reports clearance for 12 successive map revisions and counts observed and
unknown voxels in the hover envelope. It also reports which streams
contributed to each sampled revision and timing statistics for ray updates.

```bash
FOREST_SCENARIO=warehouse docker compose -f simulation/compose.yaml up -d
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh bash /control-checks/sitl-control-check.sh live-envelope
docker compose -f simulation/compose.yaml down
```

Repeat in a fresh instance with `FORESTPILOT_MAPPING_LIDAR=1` on the `up`
command to include the Gazebo X500 LiDAR. The probe allows up to 90 seconds
of wall time to settle in Hold and up to 120 seconds to confirm landing
and disarm in slower headless simulations.
[Coverage observations](../docs/development-environment.md#live-depth-coverage-in-px4-sitl)

### Compare forward and panoramic LiDAR

For the second run, set `FORESTPILOT_LIDAR_SCAN=panoramic` when starting
Compose. The profile uses 145 azimuth samples across 360° and 17 elevation
samples from −1.4 to +1.4 radians. All profiles use the same LiDAR mount,
range and update rate. The default `forward` profile uses 181 × 13 samples
across ±0.9 radians in azimuth and ±0.22 radians in elevation.
The experimental `panoramic-upper` profile uses the same sampling counts
as `panoramic` and limits the lower elevation to −0.22 radians.
[Gazebo LiDAR scan settings](https://gazebosim.org/docs/harmonic/sensors/#lidar-sensor)

```bash
FOREST_SCENARIO=warehouse FORESTPILOT_MAPPING_LIDAR=1 FORESTPILOT_LIDAR_SCAN=panoramic \
  docker compose -f simulation/compose.yaml up -d
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh bash /control-checks/sitl-control-check.sh live-envelope
docker compose -f simulation/compose.yaml down
```

`LIVE_SECTOR` counts observations of hover voxels across 12 map revisions.
The probe assigns each voxel to the largest offset from the vehicle,
using the horizontal heading for front, rear, left and right and world
vertical for above and below. `LIVE_SCAN` verifies that the raw panoramic
scans include returns from behind the sensor and reports near downward
returns within 0.65 m. Compare the sector proportions because the exact
hover poses can intersect different voxels.
`LIVE_PERMISSION` counts approved trajectory and map revision pairs.
`LIVE_PLANNING` reports the elapsed time between a goal and a timed
candidate observed on the same sampled map revision.
`LIVE_GATE` summarizes the follower, planner and safety reports seen
during the sampled map revisions. The probe timestamps the generated
selected track from live odometry. To run the primary stack in follow
mode during a probe, set `FORESTPILOT_FOLLOW_TARGET_ID=7` on the Compose
`up` command. The primary stack and the probe use separate ROS namespaces.

## Record the onboard camera

Start the recorder in the running simulation before a control probe. The
recorder subscribes to the normalized RGB topic and saves sampled raw
RGB data with the acquisition stamp and latest odometry altitude for
each frame. The default sampling stride gives 480 × 270 from the
simulated camera. Start the control probe in a second terminal and copy
the files before removing the Compose instance.

```bash
docker compose -f simulation/compose.yaml exec -T ros bash /checks/ros-sitl.sh \
  python3 /control-checks/record-camera.py /tmp/forestpilot-camera --timeout 180
docker compose -f simulation/compose.yaml cp ros:/tmp/forestpilot-camera.rgb .
docker compose -f simulation/compose.yaml cp ros:/tmp/forestpilot-camera.jsonl .
ffmpeg -f rawvideo -pixel_format rgb24 -video_size 480x270 -framerate 8 \
  -i forestpilot-camera.rgb -c:v libx264 -pix_fmt yuv420p forestpilot-camera.mp4
```

The FFmpeg example makes a quick constant-rate preview. Use the timestamps
in the JSONL file for playback paced in simulation time.
[View the onboard footage](../README.md#onboard-camera-replay)

## Standalone X500 startup check

Use the X500 configuration from the repository root to start the upstream
PX4 model in the default Gazebo world.

```sh
docker run --rm -it --init --network none --env-file simulation/configs/x500.env --entrypoint px4-gazebo px4io/px4-sitl-gazebo:v1.18.0
```

The development guide has a bounded startup check for this model.
[Standalone verification](../docs/development-environment.md#gazebo-and-px4-sitl)

- [PX4 Gazebo models and runtime settings](https://docs.px4.io/v1.18/en/simulation/px4_sitl_prebuilt_packages#configuration)
