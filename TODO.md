# ForestPilot – Master Development TODO

**Project:** ForestPilot  
**Type:** Autonomous UAV Navigation and Exploration System  
**Target environments:** Unfamiliar indoor and outdoor 3D spaces\
**Development Approach:** Simulation-first, hardware-independent architecture  
**Status:** Initial development

---

# 1. PROJECT VISION

ForestPilot is a modular autonomous navigation system for an unmanned aerial vehicle (UAV).

The primary objective is a drone that can navigate previously unknown 3D
environments and follow a selected moving target through observed free space.
Forests and indoor layouts provide different test environments for the same core.

The drone must be able to:

- Perceive its surroundings using multiple sensors.
- Estimate its current position and orientation.
- Build a 3D representation of its surroundings.
- Distinguish between free, occupied and unknown space.
- Detect obstacles such as trees, branches and other objects.
- Identify unexplored areas.
- Select exploration targets autonomously.
- Calculate safe navigation paths.
- Continuously update its navigation decisions.
- Stop or enter a safe state when navigation confidence is insufficient.

The system must eventually support both:

1. Simulation using Gazebo and PX4 SITL.
2. Physical UAV hardware using PX4 Autopilot and real sensors.

The navigation core must remain independent of the simulation and physical hardware.

**Important:** The system must never assume that unknown space is safe. Collision avoidance must account for sensor limitations, localization uncertainty, vehicle dimensions and motion constraints. No absolute collision-free guarantee should be claimed.

---

# 2. TECHNOLOGY STACK

## Core technologies

- Ubuntu 24.04 LTS
- ROS 2 Jazzy
- Gazebo Harmonic
- PX4 Autopilot
- PX4 SITL
- Python 3
- C++
- OpenCV
- Point Cloud Library (PCL)

## Navigation and robotics

- ROS 2 nodes, topics, services and actions
- TF2 coordinate transformations
- sensor_msgs
- geometry_msgs
- nav_msgs
- robot_localization
- OctoMap or another suitable 3D occupancy representation
- A* pathfinding
- Frontier-Based Exploration
- RRT* as a possible future planner
- SLAM integration as a future development stage

## Visualization

Initial:
- RViz2
- Gazebo visualization
- ROS 2 topic monitoring

Future:
- Vue 3
- TypeScript
- Three.js
- WebSocket or rosbridge-based integration

## Development tools

- Git
- GitHub
- CMake
- colcon
- pytest
- GoogleTest
- ROS 2 launch testing
- Docker where appropriate

Do not introduce unnecessary technologies without explaining their purpose.

Verify compatibility between all selected software versions before implementation.

---

# 3. ARCHITECTURAL PRINCIPLES

The following principles are mandatory.

## 3.1 Modular architecture

Each major responsibility must be implemented as an independent ROS 2 package.

Avoid creating one large monolithic node.

## 3.2 Hardware independence

The navigation system must not directly depend on Gazebo-specific APIs or PX4-specific message types.

Use abstract interfaces and adapters.

The navigation core should receive normalized sensor and state data and produce normalized navigation requests.

## 3.3 Simulation and hardware parity

The same navigation algorithms must be usable in simulation and on real hardware.

Only sensor adapters, vehicle adapters and configuration should differ.

## 3.4 Safety-first design

Safety mechanisms must be independent of AI models and web interfaces.

The system must be able to:
- Stop navigation.
- Reject invalid trajectories.
- Detect stale sensor data.
- Detect invalid localization.
- React to missing communication.
- Request an appropriate safe vehicle state.

The final flight response must remain subject to PX4 safety mechanisms.

## 3.5 Testability

Every algorithm should be testable independently of Gazebo and physical hardware whenever possible.

Use deterministic test inputs.

## 3.6 Documentation

Every significant architectural decision must be documented.

Use Architecture Decision Records (ADR).

## 3.7 No fake functionality

Do not create placeholder implementations that pretend to provide real navigation, mapping, sensor processing or safety.

Clearly distinguish implemented, simulated, mocked and planned functionality.

---

# 4. REPOSITORY STRUCTURE

Create and maintain the following project structure:

ForestPilot/

├── README.md
├── TODO.md
├── LICENSE
├── .gitignore
│
├── docs/
│   ├── architecture/
│   │   ├── system-overview.md
│   │   ├── ros2-packages.md
│   │   ├── data-flow.md
│   │   ├── coordinate-systems.md
│   │   ├── simulation-vs-hardware.md
│   │   └── safety-architecture.md
│   │
│   ├── decisions/
│   │   ├── ADR-001-technology-stack.md
│   │   ├── ADR-002-navigation-architecture.md
│   │   └── ADR-003-mapping-approach.md
│   │
│   ├── testing/
│   │   ├── testing-strategy.md
│   │   └── simulation-scenarios.md
│   │
│   └── hardware/
│       └── hardware-requirements.md
│
├── ros2_ws/
│   └── src/
│       ├── forestpilot_interfaces/
│       ├── forestpilot_bringup/
│       ├── forestpilot_sensors/
│       ├── forestpilot_localization/
│       ├── forestpilot_mapping/
│       ├── forestpilot_exploration/
│       ├── forestpilot_planning/
│       ├── forestpilot_safety/
│       ├── forestpilot_px4/
│       └── forestpilot_simulation/
│
├── simulation/
│   ├── worlds/
│   ├── models/
│   ├── configs/
│   └── scenarios/
│
├── ground_station/
│   └── frontend/
│
├── scripts/
│
└── tests/

The structure may be adjusted when justified by architectural decisions.

Do not create empty packages without a defined purpose.

---

# 5. PHASE 0 – PROJECT FOUNDATION

## 5.1 Repository preparation

- [x] Create repository structure.
- [x] Create README.md.
- [x] Create TODO.md.
- [x] Create .gitignore for ROS 2, CMake, Python and build artifacts.
- [x] Add LICENSE.
- [x] Document supported operating system and dependencies.
- [x] Document build and execution commands.

## 5.2 Architecture documentation

- [x] Create system architecture overview.
- [x] Create ROS 2 package dependency diagram.
- [x] Create data-flow diagram.
- [x] Document simulation and hardware separation.
- [x] Document coordinate conventions.
- [x] Document sensor interfaces.
- [x] Document vehicle interfaces.
- [x] Document safety architecture.
- [x] Create initial ADR documents.

## 5.3 Development environment

- [x] Verify Ubuntu 24.04.
- [x] Install ROS 2 Jazzy.
- [x] Install Gazebo Harmonic.
- [x] Install PX4 dependencies.
- [x] Install development tools.
- [x] Verify colcon build.
- [x] Verify ROS 2 communication.
- [x] Verify Gazebo startup.
- [x] Verify PX4 SITL startup.
- [x] Document environment setup.

Phase 0 checks passed in separate Ubuntu 24.04 Linux containers for ROS 2
Jazzy and PX4 SITL with Gazebo Harmonic. See the [development guide and
verification record](docs/development-environment.md#phase-0-verification-record).

Acceptance criteria:

The development environment must be reproducible from documented instructions.

Do not proceed to complex navigation implementation until the basic environment works.

---

# 6. PHASE 1 – ROS 2 CORE

## 6.1 Workspace

- [x] Create ROS 2 workspace.
- [x] Configure colcon.
- [x] Configure package naming conventions.
- [x] Configure Python and C++ package support.
- [x] Establish common logging conventions.
- [x] Establish parameter configuration conventions.

## 6.2 ROS 2 packages

Create the following packages with clearly defined responsibilities:

### forestpilot_interfaces

- [x] Define shared custom messages only where necessary.
- [x] Define navigation status messages.
- [x] Define exploration target messages.
- [x] Define safety status messages.
- [x] Define mission status messages.
- [x] Document all interfaces.

Reuse standard ROS messages whenever possible.

### forestpilot_bringup

- [x] Create system launch files.
- [x] Support simulation configuration.
- [x] Support hardware configuration.
- [x] Load configuration files.
- [x] Validate required parameters.
- [x] Provide clear startup diagnostics.

### forestpilot_sensors

- [x] Define normalized sensor interfaces.
- [x] Validate incoming sensor timestamps.
- [x] Detect missing sensor messages.
- [x] Detect invalid measurements.
- [x] Implement sensor status reporting.

Phase 1 runtime validates IMU input. Camera and LiDAR processing are tracked
in Phase 3.

### forestpilot_localization

- [x] Define normalized pose interface.
- [x] Define odometry interface.
- [x] Integrate simulated localization initially.
- [x] Prepare future SLAM integration.
- [x] Monitor localization validity.

### forestpilot_mapping

- [x] Define occupancy map interface.
- [x] Define mapping configuration.
- [x] Prepare 3D mapping architecture.

### forestpilot_exploration

- [x] Define exploration target interface.
- [x] Define exploration state machine.
- [x] Prepare frontier exploration architecture.

### forestpilot_planning

- [x] Define global path interface.
- [x] Define local trajectory interface.
- [x] Define collision-checking interface.

### forestpilot_safety

- [x] Define system safety states.
- [x] Define safety event messages.
- [x] Implement sensor timeout monitoring.
- [x] Implement localization validity monitoring.
- [x] Implement navigation permission checks.

The permission checks require fresh input health and matching independent
clearance. The clearance provider and command execution remain later phases.

### forestpilot_px4

- [x] Create PX4 communication adapter.
- [x] Document PX4 interface boundaries.
- [x] Prepare vehicle state translation.
- [x] Prepare trajectory command translation.
- [x] Keep all PX4-specific functionality outside the navigation core.

### forestpilot_simulation

- [x] Create Gazebo integration.
- [x] Create simulation launch files.
- [x] Define simulated vehicle configuration.
- [x] Define sensor simulation configuration.
- [x] Define environment configuration.

Acceptance criteria:

All packages must build successfully.

Basic nodes must be launchable and their interfaces must be discoverable through ROS 2 CLI.

Phase 1 acceptance passed on ROS 2 Jazzy. All 11 ForestPilot packages built,
14 tests passed, and the launched core and adapters exchanged ROS 2 messages.
See the [verification record](docs/development-environment.md#phase-1-verification-record).

---

# 7. PHASE 2 – DRONE SIMULATION

## 7.1 PX4 SITL

- [x] Integrate PX4 SITL.
- [x] Verify vehicle startup.
- [x] Verify telemetry communication.
- [x] Verify ROS 2 PX4 bridge.
- [x] Verify vehicle state reporting.
- [x] Verify simulation shutdown and restart.

Use the official PX4 ROS 2 integration and documented communication interfaces.

## 7.2 Gazebo environment

- [x] Create initial forest world.
- [x] Add ground plane.
- [x] Add trees.
- [x] Add tree trunks with different diameters.
- [x] Add branches at different heights.
- [x] Add smaller obstacles.
- [x] Add irregular spacing between trees.
- [x] Add narrow passages.
- [x] Add open areas.
- [x] Add different forest densities.

## 7.3 Simulated drone

- [x] Configure quadcopter model.
- [x] Configure vehicle dimensions.
- [x] Configure physics.
- [x] Configure camera.
- [x] Configure depth sensor.
- [x] Configure IMU.
- [x] Configure simulated odometry.
- [x] Verify sensor topics.
- [x] Verify coordinate frames.

## 7.4 Simulation scenarios

Create repeatable scenarios:

- [x] Open forest.
- [x] Medium-density forest.
- [x] Dense forest.
- [x] Narrow passage.
- [x] Isolated tree.
- [x] Multiple closely spaced trees.
- [x] Complex obstacle arrangement.

Acceptance criteria:

A simulated vehicle must start reliably in the Gazebo environment and publish valid sensor data.

No autonomous navigation is required yet.

Phase 2 acceptance passed. The disarmed X500 published valid sensor data and
live PX4 status to ROS 2 in all seven worlds. Stopping and restarting SITL in
the medium forest verified telemetry expiry, reconnection and sensor recovery.
[Verification record](docs/development-environment.md#phase-2-verification-record)

---

# 8. PHASE 3 – SENSOR PROCESSING

## 8.1 Camera processing

- [x] Subscribe to RGB images.
- [x] Subscribe to depth images.
- [x] Validate image dimensions.
- [x] Validate timestamps.
- [x] Handle missing frames.
- [x] Handle invalid depth measurements.
- [x] Convert valid depth measurements into spatial data.
- [x] Skip normalized image copies for topics with no subscribers.

## 8.2 LiDAR processing

- [x] Define point cloud input.
- [x] Validate point cloud data.
- [x] Remove invalid points.
- [x] Apply configurable filtering.
- [x] Transform point clouds into a common coordinate frame.
- [x] Prepare point cloud data for mapping.

## 8.3 Sensor fusion preparation

- [x] Define timestamp synchronization.
- [x] Define coordinate transformations.
- [x] Document sensor frame conventions.
- [x] Prepare camera and IMU synchronization.
- [x] Prepare future LiDAR and IMU integration.

Acceptance criteria:

The system must correctly receive, validate and publish normalized sensor data.

Phase 3 acceptance passed. The forest simulation publishes normalized RGB,
depth and LiDAR with preserved acquisition timestamps, calibrated frames
and watchdog reports. The live check verifies time and frame alignment with
IMU. [Verification record](docs/development-environment.md#phase-3-verification-record)

---

# 9. PHASE 4 – LOCALIZATION

The initial implementation should use simulated ground-truth odometry for algorithm development.

Do not confuse ground-truth simulation data with a real-world localization solution.

## 9.1 Initial localization

- [x] Subscribe to simulated odometry.
- [x] Publish normalized vehicle pose.
- [x] Publish vehicle orientation.
- [x] Track localization timestamps.
- [x] Detect stale localization.
- [x] Validate coordinate frames.
- [x] Visualize vehicle pose in RViz2.

## 9.2 Future localization

Prepare integration points for:

- [x] Visual Odometry.
- [x] Visual-Inertial Odometry.
- [x] LiDAR-Inertial Odometry.
- [x] SLAM.
- [x] robot_localization.

Evaluate ORB-SLAM3, RTAB-Map and FAST-LIO2 before selecting an implementation.
The provider interface and upstream comparison are recorded in the
[localization decision](docs/decisions/ADR-004-localization-sources.md).

Acceptance criteria:

The localization module must provide a consistent vehicle pose and explicit validity information.

Phase 4 acceptance passed. Gazebo odometry, normalized pose and orientation,
and the vehicle TF share their acquisition stamp. RViz rendered the live
pose. An alternate odometry publisher verified replacement, frame rejection,
expiry and clock-reset recovery. [Verification record](docs/development-environment.md#phase-4-verification-record)

---

# 10. PHASE 5 – 3D ENVIRONMENT MAPPING

This is one of the central components of ForestPilot.

## 10.1 Occupancy representation

- [x] Select an initial 3D occupancy representation.
- [x] Document the selection.
- [x] Define voxel resolution.
- [x] Define map boundaries.
- [x] Define map coordinate frame.
- [x] Implement occupied space representation.
- [x] Implement free space representation.
- [x] Implement unknown space representation.
- [x] Implement map updates.
- [x] Implement configurable map parameters.

## 10.2 Depth-to-map conversion

- [x] Convert depth data into 3D points.
- [x] Transform points into the map frame.
- [x] Integrate valid observations.
- [x] Update occupied voxels.
- [x] Update observed free space.
- [x] Preserve unknown space where no observation exists.
- [x] Handle invalid depth measurements.
- [x] Prevent invalid sensor data from clearing occupied space.
- [x] Fuse opt-in LiDAR and depth observations at their calibrated acquisition poses.

## 10.3 Mapping performance

- [x] Measure map update time.
- [x] Measure memory consumption.
- [x] Measure point cloud processing time.
- [x] Reduce snapshot conversion time and memory in mapping consumers.
- [x] Implement configurable map resolution.
- [x] Evaluate map update frequency.

## 10.4 Visualization

- [x] Visualize occupancy map in RViz2.
- [x] Visualize point cloud.
- [x] Visualize vehicle position.
- [x] Visualize coordinate frames.
- [x] Visualize observed and unknown areas.

Acceptance criteria:

The system must produce a consistent 3D occupancy representation from simulated sensor data.

The map must not classify unobserved areas as free.

Phase 5 acceptance passed. Calibrated Gazebo depth produced revisioned maps
with occupied endpoints, observed free space and unknown in-bounds cells.
The mapping probe exercised faults and clock reset, and RViz rendered the
occupancy view. [Verification record](docs/development-environment.md#phase-5-verification-record)

---

# 11. PHASE 6 – OBSTACLE DETECTION

## 11.1 Obstacle representation

- [x] Extract obstacles from occupancy map.
- [x] Represent obstacle locations in 3D.
- [x] Account for drone dimensions.
- [x] Define configurable safety margins.
- [x] Prepare obstacle inflation.
- [x] Handle sensor uncertainty.

## 11.2 Collision checking

- [x] Implement point collision checks.
- [x] Implement vehicle-volume collision checks.
- [x] Check candidate paths against occupied space.
- [x] Reject paths entering unknown space unless explicitly authorized by a separate exploration policy and verified sensing constraints.
- [x] Check trajectory clearance.
- [x] Provide collision-checking diagnostics.

## 11.3 Dynamic obstacles

Future development:

- [ ] Detect moving objects.
- [ ] Track object movement.
- [ ] Estimate motion.
- [ ] Predict short-term obstacle positions.
- [ ] Evaluate trajectory conflicts.

Selected-target follow now has separate verification from dynamic avoidance.

- [x] Accept a fresh position track for an explicitly selected identity.
- [x] Plan bounded approaches with stand-off and withdraw stale or obstructed goals.
- [x] Exercise the same occupancy and clearance interfaces in an indoor warehouse.
- [x] Fly one bounded approach from a selected track and verify Hold on track loss in PX4 SITL.
- [x] Verify independently cleared trajectory handoff on one map revision in PX4 SITL.
- [x] Generate and execute planner successors on one corridor revision in PX4 SITL.
- [x] Revalidate the executing route across controlled map revisions and verify Hold on a blocked route in PX4 SITL.
- [x] Reject a delayed successful clearance response after the pending successor's map revision changes.
- [x] Measure live depth coverage of an airborne follow envelope in the forest and warehouse.
- [x] Compare live map coverage and ray update latency with optional LiDAR.
- [x] Measure directional hover coverage and near returns with panoramic LiDAR in PX4 SITL.
- [x] Report why the selected follow goal is withheld through retained ROS diagnostics.
- [ ] Establish observed free coverage of the full follow envelope and verify sustained follow with a live map.
- [ ] Integrate onboard detection and identity tracking for people and vehicles.
- [ ] Verify a complete follow flight against a moving target in simulation.

Acceptance criteria:

A candidate trajectory intersecting known occupied space must be rejected.

Static clearance acceptance passed. The service rejected paths through
occupied voxels in three Gazebo forests. The controlled ROS check also
verified known-free, unknown and boundary outcomes and map expiry.
[Verification record](docs/development-environment.md#phase-6-static-clearance-verification)

---

# 12. PHASE 7 – FRONTIER-BASED EXPLORATION

This module decides where the drone should explore next.

## 12.1 Frontier detection

- [x] Identify free voxels adjacent to unknown voxels.
- [x] Group adjacent frontier voxels.
- [x] Remove invalid frontier candidates.
- [x] Remove unreachable candidates.
- [x] Calculate frontier positions.
- [x] Visualize frontier locations.

## 12.2 Exploration target selection

- [x] Evaluate candidate frontiers.
- [x] Estimate travel distance.
- [x] Estimate expected information gain.
- [x] Account for localization confidence.
- [x] Account for available free space.
- [x] Account for sensor visibility.
- [x] Select an exploration target.
- [x] Reevaluate targets when the map changes.

## 12.3 Exploration state machine

Implement states:

- IDLE
- INITIALIZING
- EXPLORING
- TARGET_SELECTED
- NAVIGATING
- REPLANNING
- PAUSED
- COMPLETED
- FAILED
- ABORTED

Document all valid state transitions.
The legal transitions and operational events are recorded in the
[frontier exploration decision](docs/decisions/ADR-006-frontier-observation-poses.md).

## 12.4 Exploration completion

- [x] Detect absence of valid frontiers.
- [x] Distinguish completed exploration from temporarily unavailable frontiers.
- [x] Detect exploration stagnation.
- [x] Detect unreachable exploration areas.
- [x] Produce mission summary.

Acceptance criteria:

The system must identify exploration frontiers and select reachable targets without assuming unknown space is safe.

Phase 7 acceptance passed. The controlled ROS scenario selected an
observation pose whose preview passed independent clearance, then exercised
replanning, completion and stagnation. Three stationary Gazebo worlds
withheld an unsafe target when the start envelope lacked observed free space.
[Verification record](docs/development-environment.md#phase-7-exploration-verification)

---

# 13. PHASE 8 – PATH PLANNING

## 13.1 Global planner

Start with A* over a 3D occupancy representation.

- [x] Define 3D grid neighbors.
- [x] Implement 3D A*.
- [x] Define heuristic.
- [x] Define traversal cost.
- [x] Reject occupied cells.
- [x] Reject unobserved cells for ordinary transit.
- [x] Account for vehicle clearance.
- [x] Return a sequence of valid waypoints.
- [x] Implement planner tests.

## 13.2 Local planner

- [x] Implement local planning region.
- [x] Generate candidate trajectories.
- [x] Evaluate collision clearance.
- [x] Evaluate movement constraints.
- [x] Account for vehicle velocity.
- [x] Account for acceleration limits.
- [x] Select a valid trajectory.
- [x] Replan when obstacles or localization change.
- [x] Dispatch promptly when a map and goal for the same revision become available.

## 13.3 Trajectory validation

- [x] Validate trajectory timestamps.
- [x] Validate velocity constraints.
- [x] Validate acceleration constraints.
- [x] Validate occupied-space clearance.
- [x] Validate sensor coverage and known-free-space requirements.
- [x] Reject invalid trajectories.
- [x] Publish planning diagnostics.

Future evaluation:

- RRT*
- Sampling-based motion planning
- Model Predictive Control
- Other suitable trajectory optimization methods

Acceptance criteria:

The planner must return valid paths through known free space and reject paths that intersect occupied or insufficiently observed space.

Phase 8 acceptance passed. The controlled ROS fixture found a vertical
detour, produced a timed local candidate accepted by independent clearance
and withdrew candidates for blocked or expired inputs. The planner also
launched with the disarmed X500 in Gazebo.
[Verification record](docs/development-environment.md#phase-8-path-planning-verification)

---

# 14. PHASE 9 – SAFETY SUPERVISOR

This module is independent of AI and exploration decisions.

## 14.1 Safety conditions

- [x] Monitor sensor availability.
- [x] Monitor sensor freshness.
- [x] Monitor localization validity.
- [x] Monitor map validity.
- [x] Monitor planner status.
- [x] Monitor vehicle state.
- [x] Monitor trajectory validity.
- [x] Monitor communication health.
- [x] Monitor battery status when available.

## 14.2 Safety states

Implement:

- NORMAL
- DEGRADED
- STOP_REQUESTED
- EMERGENCY
- RECOVERY_PENDING

Document transitions and recovery conditions.

## 14.3 Safety behavior

- [x] Reject invalid trajectory requests.
- [x] Reject stale commands.
- [x] Detect missing sensor data.
- [x] Detect invalid localization.
- [x] Prevent navigation when safety conditions are not satisfied.
- [x] Request the configured safe vehicle response.
- [x] Log safety events.
- [x] Test all failure scenarios.

Do not assume that publishing zero velocity is universally equivalent to a safe response. Vehicle response must be defined and verified against the actual autopilot mode and flight conditions.

Acceptance criteria:

Safety conditions must be testable independently of the navigation planner.

Phase 9 acceptance passed. The supervisor issued and revoked short-lived
candidate permission and published Hold or Land requests in the controlled
ROS fixture. The disarmed X500 remained inhibited during live connection
and link expiry. Phase 10 connects those requests to PX4 mode commands.
[Verification record](docs/development-environment.md#phase-9-navigation-safety-verification)

---

# 15. PHASE 10 – PX4 INTEGRATION

## 15.1 PX4 adapter

- [x] Integrate official PX4 ROS 2 communication.
- [x] Document PX4 message interfaces.
- [x] Translate vehicle telemetry.
- [x] Translate vehicle status.
- [x] Translate normalized navigation requests.
- [x] Validate coordinate transformations.
- [x] Validate command freshness.
- [x] Monitor PX4 connection.
- [x] Handle communication loss.

## 15.2 Simulation integration

- [x] Connect navigation stack to PX4 SITL.
- [x] Verify telemetry.
- [x] Verify vehicle status.
- [x] Verify command interface.
- [x] Test controlled simulated movement.
- [x] Test loss of communication.
- [x] Test safety transitions.

## 15.3 Hardware preparation

- [x] Document supported flight controllers.
- [x] Document companion computer requirements.
- [x] Document sensor interfaces.
- [x] Document power requirements.
- [x] Document mounting requirements.
- [x] Document hardware-specific calibration.
- [x] Document manual override requirements.

Do not enable unrestricted real-world autonomous flight as part of this phase.

Phase 10 acceptance passed in the isolated SITL profile. The controlled
open-forest fixture verified a short eastward move, a confirmed transition
to Hold after revocation, and PX4's Return response when the control stream
stopped. Hardware preparation is documented for future bench verification.
[Verification record](docs/development-environment.md#phase-10-px4-sitl-verification)

---

# 16. PHASE 11 – VISUALIZATION

Initial visualization uses RViz2.

## 16.1 RViz2

- [ ] Display vehicle position.
- [ ] Display vehicle orientation.
- [ ] Display sensor point clouds.
- [ ] Display occupancy map.
- [ ] Display detected obstacles.
- [ ] Display exploration frontiers.
- [ ] Display exploration targets.
- [ ] Display global paths.
- [ ] Display local trajectories.
- [ ] Display safety events.

## 16.2 Future Ground Station

Create a separate Vue 3 + TypeScript frontend.

Planned pages:

- Dashboard
- Live 3D Map
- Sensor Monitor
- Navigation Monitor
- Exploration Progress
- Mission History
- System Diagnostics

The frontend must be observational initially.

It must not bypass the ROS 2 safety layer or directly control PX4.

Use a documented communication gateway between the frontend and ROS 2.

---

# 17. PHASE 12 – TESTING

Testing is mandatory throughout development.

## 17.1 Unit tests

- [ ] Test occupancy map operations.
- [ ] Test coordinate transformations.
- [ ] Test frontier detection.
- [ ] Test exploration target selection.
- [ ] Test A*.
- [ ] Test collision checking.
- [ ] Test trajectory validation.
- [ ] Test safety state transitions.

## 17.2 Integration tests

- [ ] Test sensor-to-mapping flow.
- [ ] Test mapping-to-exploration flow.
- [ ] Test exploration-to-planning flow.
- [ ] Test planning-to-safety flow.
- [ ] Test PX4 adapter.
- [ ] Test complete ROS 2 launch.

## 17.3 Simulation tests

Test at least these environments:

- [ ] Open environment.
- [ ] Sparse forest.
- [ ] Medium-density forest.
- [ ] Dense forest.
- [ ] Narrow passages.
- [ ] Irregular obstacle placement.
- [ ] Sensor dropout.
- [ ] Invalid depth measurements.
- [ ] Localization degradation.
- [ ] Communication loss.

## 17.4 Evaluation metrics

Measure:

- Collision count.
- Minimum obstacle clearance.
- Explored volume.
- Exploration coverage.
- Path length.
- Planning latency.
- Mapping latency.
- Mission completion rate.
- Localization error.
- CPU and memory consumption.

Save experiment configurations and results so different algorithm versions can be compared.

---

# 18. PHASE 13 – PERFORMANCE AND OPTIMIZATION

- [ ] Measure ROS 2 node execution times.
- [ ] Measure sensor processing latency.
- [x] Measure voxel integration and occupancy decoding in recorded warehouse data.
- [x] Measure planner dispatch and clearance latency on recorded or matched live revisions.
- [x] Profile CPU quota use and peak memory of the ROS service during live warehouse exploration.
- [x] Record warehouse sensor inputs and profile mapping and planning at a fixed playback rate without Gazebo.
- [x] Reduce frontier reachability and visibility computation and compare complete search outputs against the original implementation.
- [x] Exercise map, goal and independent clearance arriving out of order during lease renewal.
- [x] Record per-revision timing from map receipt through independent clearance and adapter binding under CPU limits.
- [x] Capture the permission and clocks observed by the planner when it rejects map revalidation.
- [x] Retain fresh localization evidence while a newer healthy report waits for the planner's ROS clock.
- [x] Capture the adapter's bound and pending permissions when control output is inhibited.
- [x] Retain a fresh exploration target while healthy localization waits for the ROS clock and record the input behind automatic pauses.
- [x] Record the planner's reason and input timestamps when it withdraws an active candidate.
- [x] Queue early healthy reports in the supervisor while enforcing the original permission deadlines.
- [x] Preserve the active exploration target while a valid localization pose waits for the ROS clock.
- [x] Keep the original PX4 permission deadline while a same-revision renewal waits for the ROS clock.
- [x] Check direct observation paths that fit the distance limit when routes through voxel centers yield no viewpoint.
- [x] Exercise loss of both Offboard service replies and observe automatic recovery through disarm.
- [x] Measure and reduce the time before the single Offboard retry.
- [x] Evaluate and verify C++ optimizations for voxel integration and occupancy decoding.
- [ ] Profile CPU, memory, temperature and sensor-to-plan latency on an ARM companion computer.
- [ ] Evaluate sensor resolution trade-offs.
- [ ] Evaluate map resolution trade-offs.
- [ ] Test performance under dense forest conditions.

Do not optimize prematurely.

First establish correctness and reproducibility.

---

# 19. PHASE 14 – HARDWARE TRANSITION

Only after sufficient simulation testing.

## 19.1 Hardware design

- [ ] Select compatible flight controller.
- [ ] Select companion computer.
- [ ] Select camera.
- [ ] Evaluate LiDAR requirements.
- [ ] Evaluate IMU requirements.
- [ ] Evaluate power consumption.
- [ ] Evaluate total vehicle weight.
- [ ] Evaluate available flight time.
- [ ] Document hardware architecture.

## 19.2 Hardware-in-the-loop

- [ ] Prepare HIL test architecture.
- [ ] Validate communication.
- [ ] Validate sensor interfaces.
- [ ] Validate coordinate transformations.
- [ ] Validate safety behavior.
- [ ] Verify manual override.

## 19.3 Physical testing

- [ ] Begin with restrained or otherwise appropriately controlled hardware tests.
- [ ] Validate sensors independently.
- [ ] Validate localization in a controlled environment.
- [ ] Validate obstacle perception.
- [ ] Validate safety supervisor.
- [ ] Validate manual takeover.
- [ ] Perform supervised flight testing only in a suitable legal test environment.
- [ ] Progressively expand test scenarios after documented safety reviews.

Never treat successful Gazebo simulation as proof of real-world collision avoidance.

---

# 20. PHASE 15 – DOCUMENTATION AND OPEN SOURCE PRESENTATION

- [ ] Create professional README.
- [ ] Add architecture diagrams.
- [ ] Add ROS 2 package documentation.
- [ ] Add setup instructions.
- [ ] Add simulation instructions.
- [ ] Add test instructions.
- [ ] Add example screenshots.
- [ ] Record demonstration videos.
- [ ] Document known limitations.
- [ ] Document tested software versions.
- [ ] Document future development.
- [ ] Maintain changelog.
- [ ] Maintain GitHub issues and milestones.

The repository should be understandable to an external developer without requiring access to private conversations or undocumented configuration.

---

# 21. DEFINITION OF DONE

A task is complete only when:

1. The implementation exists.
2. The implementation follows the architecture.
3. Relevant tests exist.
4. Tests pass.
5. Documentation is updated.
6. No fake functionality is presented as complete.
7. Dependencies are documented.
8. The implementation has been reviewed for safety where relevant.

Do not mark an entire phase complete merely because its files have been generated.

---

# 22. MVP RELEASE CRITERIA – FORESTPILOT 0.1

The first public MVP is considered complete when:

- A simulated quadcopter runs in Gazebo.
- PX4 SITL communicates with ROS 2.
- Simulated sensors publish valid data.
- The system receives vehicle pose and sensor measurements.
- A 3D occupancy map is generated.
- Free, occupied and unknown space are distinguished.
- Exploration frontiers are detected.
- An exploration target is selected.
- A valid path is calculated through known free space.
- Invalid trajectories are rejected.
- Safety conditions are monitored.
- RViz2 visualizes the complete navigation process.
- Automated tests cover the principal algorithms.
- The entire simulation can be started using documented launch commands.

The MVP must demonstrate autonomous exploration in simulation.

It does not need to demonstrate real-world autonomous forest flight.

---

# 23. CODEX WORKING INSTRUCTIONS

Follow these rules during every development session:

1. Read TODO.md before starting work.
2. Read relevant architecture documentation.
3. Identify the smallest logically complete task.
4. Inspect existing code before modifying anything.
5. Never overwrite working functionality without understanding its purpose.
6. Implement only the requested task and necessary dependencies.
7. Do not silently introduce new technologies.
8. Verify library and ROS 2 API compatibility.
9. Add tests for new functionality.
10. Run relevant builds and tests.
11. Update TODO.md after completing a task.
12. Update documentation when architecture changes.
13. Report unresolved problems honestly.
14. Never claim that a simulation or physical test succeeded unless it was actually executed.
15. Do not implement unrestricted real-world flight capabilities without explicit review.

## Required response after each task

Provide:

- What was implemented.
- Which files were created or modified.
- Architectural decisions.
- Build results.
- Test results.
- Known limitations.
- Recommended next task.

## Current development priority

Phase 10 acceptance passed in PX4 SITL. Visualization (Phase 11) and
system verification (Phase 12) continue alongside compute profiling
(Phase 13). Before selecting hardware in Phase 14, verify the actual sensor
rate, end-to-end latency and thermal headroom on an ARM companion. Keep
the measured test configuration and results in the
[compute budget](README.md#onboard-compute-budget).
