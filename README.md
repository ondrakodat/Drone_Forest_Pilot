# ForestPilot

**Simulation-first UAV navigation in unfamiliar 3D environments.**

ForestPilot is building a navigation stack that can map an unfamiliar 3D
environment, choose where to explore or follow a selected moving track, and
plan motion through observed free space. Gazebo and PX4 provide inputs
through ROS 2 adapters. Forest layouts and an indoor warehouse exercise the
same mapping and navigation core.

[100 m speed test](#100-m-speed-test) · [Flight replay in Vue](#flight-replay-in-vue) · [Live map](#live-map-from-px4-sitl) · [Prepared flight course](#prepared-flight-course) ·
[Prepared forest routes](#prepared-forest-routes) ·
[Onboard camera](#onboard-camera-replay) ·
[Test results](#verified-test-results) · [Compute budget](#onboard-compute-budget) ·
[Quick start](#quick-start) · [Capabilities](#current-capabilities) ·
[Architecture](#architecture) · [Development status](#development-status)

## 100 m speed test

**The simulated X500 cruised at 30.16 and 30.17 km/h in two real-time
flights.** Both runs used headless Gazebo, PX4 SITL and ROS 2. The vehicle
accelerated for eight seconds, cruised for four and braked for eight.
PX4 returned to Hold, landed and disarmed on both runs.

[![Accelerated telemetry replay of the second 100 m flight showing the vehicle's progress, speed curve and distance.](docs/media/speed-track.gif)](docs/media/speed-track.mp4)

[Watch at normal speed (MP4, 21 s)](docs/media/speed-track.mp4) ·
[Download the measurements (JSON)](docs/media/speed-track.json) ·
[Run the test](simulation/README.md#fly-the-30-kmh-straight-track-with-a-4-gb-budget)

The 4× preview and video reconstruct run 2 from logged odometry deviations
and the planned profile, interpolated between samples. The marker shows
progress along the track. Cruise speed below comes from measured displacement
over the cruise interval.

| Run | Cruise speed | Simulated time / wall time | Distance at rest | Max lateral error | Max along-track error |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1 | 30.155 km/h | 0.9976× | 100.456 m | 0.226 m | 1.258 m |
| 2 | 30.167 km/h | 0.9992× | 100.419 m | 0.093 m | 1.192 m |

**Memory budget.** The two containers shared a total allocation of 3,800 MiB
(3.98 GB) with swap disabled. In both runs, ROS 2 peaked at 538.2 MiB and
Gazebo with PX4 at 143.0 MiB. Their sum of 681.2 MiB is an upper bound on
simultaneous use. It excludes the host OS and Docker VM overhead.

**Scope.** This straight, obstacle-free course uses a prepared map, fixed
world axes and track-specific controller settings and tolerances. Cameras,
LiDAR rendering and live mapping were off. Autonomous obstacle avoidance
at 30 km/h in an unfamiliar forest remains unverified.

## Flight replay in Vue

Replay locally computed flights through a forest, a building and an indoor
obstacle course from a trailing camera or FPV. The player links all four
visualizations to the recording timeline and shows the measured cost of ray
casting and voxel integration. It opens additional ForestPilot Replay JSON
files directly in the browser.
[Run the player or export a recording](web/README.md).

## Live map from PX4 SITL

![Recorded warehouse occupancy map. The left panel shows a 3D cutaway of free and occupied voxels, and the right panel shows a horizontal section at 2.6 metres. The X500 pose and live voxel count update as the simulation advances.](docs/media/warehouse-live-map.gif)

This shortened replay uses real `/forestpilot/mapping/occupancy` messages
from the Gazebo warehouse and the corresponding PX4 SITL run. The map uses
depth and panoramic LiDAR returns. Teal marks observed free space, orange
marks occupied voxels, and dark cells in the horizontal section mark unknown
space. The white marker follows the X500 pose.

On an Ubuntu desktop that shares the running mapper's ROS graph, source the
workspace and open the live RViz view. The mapper publishes 3D markers and a
horizontal slice in `odom`. Turn on **Horizontal slice** or **Depth returns**
to inspect the map alongside its sensor input.

```bash
ros2 launch forestpilot_bringup localization_view.launch.py view:=mapping
```

[Run the live mapping check and open the RViz view](simulation/README.md#verify-and-view-the-3d-occupancy-map)

### Obstacle detected during Offboard

![Two horizontal slices of recorded warehouse occupancy. One highlighted voxel at each height changes from free to occupied after Gazebo inserts a box.](docs/media/warehouse-obstacle-live-map.png)

The slices show two successive live revisions from the same flight. The
newly occupied cells intersected the padded stopping envelope, and PX4
confirmed Hold. [Test and timing details](docs/development-environment.md#sensor-detected-obstacle-in-px4-sitl)

## Prepared flight course

![3D drawing of the test hall with a suspended beam, diagonal climb and descent, and a vertical cross-section of the routes under the beam.](docs/media/prepared-flight-course.png)

The 8 × 6 × 5 m test hall uses one model for Gazebo's collision geometry
and the prepared voxel map. The default suite flies a diagonal climb,
a diagonal descent and a decreasing-altitude route under a suspended beam.
A higher path has the same horizontal endpoint and must be rejected when
its padded envelope touches the beam. Gazebo odometry verifies measured
motion on all relevant axes. [Run the 3D course](simulation/README.md#fly-the-prepared-test-course)

### Four linked 3D legs

![Accelerated replay showing measured X, Y and Z motion through four linked checkpoints, with the altitude history beside the path.](docs/media/prepared-course-replay.gif)

The prepared route covers 1.36 m in four legs. Three clear successor
trajectories take over while PX4 stays in Offboard. The probe also proposes
an altitude jump and checks that the current lease remains active. The replay
uses the measured Gazebo odometry from one passing run.
[Linked route and measurements](simulation/README.md#fly-linked-3d-legs)

## Prepared forest routes

![Two prepared forest maps with trees, branches and low obstacles, showing the planned checkpoints, measured paths and altitude profiles.](docs/media/prepared-forest-routes.png)

The slalom and switchback each use six 3D legs over approximately 11 m.
PX4 turns to face each leg and confirms Hold at each checkpoint. The
tests record measured XYZ and heading while checking each leg against a
prepared map built from the same trees and branches as the Gazebo world.
[Run the two forest maps](simulation/README.md#fly-the-prepared-forest-routes)

## Onboard camera replay

![Onboard RGB replay from the X500's forward camera during simulated takeoff, hover and landing in the warehouse. The overlay displays the simulation time and odometry altitude.](docs/media/warehouse-fpv.gif)

The footage comes from the simulated Oak-D RGB camera during a separate
warehouse coverage run. The preview is shortened and the MP4 follows the
recorded simulation time. This run stayed in PX4 Hold during sampling
and ended with landing and disarm.

[Watch the MP4](docs/media/warehouse-fpv.mp4) ·
[Record another camera run](simulation/README.md#record-the-onboard-camera)

## Verified test results

![Verification charts. Median C++ depth and LiDAR updates fell from 4.82 to 4.17 milliseconds. The upper panoramic LiDAR profile gave 12 clear approaches out of 12 in the warehouse and 12 unknown out of 12 in the open forest.](docs/media/verification-results.png)

| Verification | Recorded result |
| --- | --- |
| ROS 2 Jazzy workspace | 12 packages checked and 116 tests passed, including trajectory tracking, obstacle rejection, frontier comparisons, input timing and permission renewal. |
| C++ voxel update replay | Depth and LiDAR median fell from 4.819 to 4.165 ms. The output map and voxel insertion order matched across all replayed revisions. |
| Occupancy snapshot readers | At 18,152 voxels, median construction fell from 132.769 to 15.228 ms. The map and swept-clearance results matched. |
| Native decoding of live occupancy | On 25 warehouse snapshots, median time from ROS bytes to a checked snapshot fell from 60.259 to 3.720 ms. Snapshots and clearance results matched. |
| Timed trajectory clearance | Median fell from 4.370 to 1.261 ms for a short path with stationary windows. All 600 comparison cases returned identical results and voxel-budget counts. |
| Planner dispatch on live map revisions | The warehouse goal-to-candidate median fell from 30.052 to 2.824 ms across matching revisions. The supervisor granted zero motion permissions. |
| Frontier search on recorded warehouse maps | Median search time fell from 64.381 to 41.398 ms on the first search of a snapshot and from 63.859 to 3.424 ms when searching it again. All 30 maps produced identical results in the replay. |
| Frontier search on generated 3D maps | Median fell from 122.415 to 89.804 ms across 12 searches. All selected poses, paths, visibility scores and frontier results matched. [Repeat the comparison](simulation/README.md#benchmark-frontier-search) |
| Live warehouse map in PX4 Hold | The upper panoramic profile gave 12 clear approaches out of 12 on the 0.30 m corridor. The supervisor granted zero motion permissions. The track and PX4 link expired, and the planner lacked a current goal. |
| Live warehouse exploration probe | In matched four-run series, both versions passed 4/4. The median planned duration fell from 11.81 to 8.99 s and median live map-to-goal delay fell from 246.24 to 76.75 ms. The repeat runner confirmed three more arrivals, including one after the selected-goal refresh update. Each pass required measured arrival, confirmed Hold, landing and disarm. |
| Prepared 3D flight course | The repeat series passed all 8 cases. Six flights exercised altitude changes and reached their checkpoints within 0.08 m. Both higher north paths were rejected with zero Offboard setpoints while independent clearance approved the lower paths at the same XY. |
| Linked 3D flight legs | Three repeated four-leg flights passed. PX4 stayed in Offboard across all nine handoffs and rejected each proposed altitude jump. Measured net displacement was 0.956–1.011 m, and proposal-to-activation delay was 67–138 ms. |
| Prepared forest routes | Both six-leg flights passed. Gazebo odometry measured 11.85 m in the slalom and 10.73 m in the switchback, with turns up to 68.4° between checkpoints. Each run ended with confirmed Hold, landing and disarm. |
| Obstacle detected by live warehouse sensors | With a 0.63 s map period, three of four recent tests passed. On passes, inhibition followed receipt of the occupied map by 16.86–20.07 ms. The full interval from the spawn request was 391.24–808.87 ms. At 0.30 s, all six attempts withheld Offboard during authorization. |
| Live open-forest map in PX4 Hold | The same profile gave 12 unknown approaches out of 12. Much of the overhead envelope remained unobserved. |
| Map updates before and after Offboard | In the controlled corridor, the adapter bound an independently cleared revision in Hold in 15.57 ms. A later blocked revision inhibited setpoints in 7.51 ms with zero late setpoints. PX4 confirmed Hold, landed and disarmed. |
| Map update with the Offboard reply delayed | In PX4 SITL, the adapter accepted a renewed revision in 17.97 ms while PX4 reported Offboard and the command reply was held. Setpoints and movement followed release of the reply. |
| Offboard command reply withheld | The adapter bound a new revision in 11.24 ms and received a matching reply from its single retry while the first reply stayed withheld. PX4 then moved after confirmation, returned to Hold, landed and disarmed. |
| Controlled PX4 follow and map handoff | A passing two-leg run moved the X500 0.39 m. Two reruns ended before the blocked update because handoff or PX4 telemetry expired. The separate delayed-clearance fixture rejected the obsolete candidate. |

[Detailed verification and timings](docs/development-environment.md#voxel-ray-traversal-timing) ·
[Live warehouse and forest runs](docs/development-environment.md#panoramic-lidar-coverage-by-direction) ·
[Planner timing](docs/development-environment.md#planner-dispatch-on-matching-live-inputs) ·
[Live exploration probe](simulation/README.md#exercise-a-live-exploration-leg) ·
[Sensor-detected obstacle check](simulation/README.md#verify-hold-after-a-sensor-detected-obstacle) ·
[Obstacle timing by map period](docs/development-environment.md#obstacle-response-by-map-publication-period) ·
[Native decoding measurements](docs/development-environment.md#native-occupancy-decoding) ·
[Repeat the warehouse tests](simulation/README.md#repeat-warehouse-checks)

## Onboard compute budget

**The original 0.5× series passed at two logical-core equivalents and
1 GiB of RAM for the ROS service.** All three repetitions passed. Peak memory was
801.6–803.0 MiB with zero out-of-memory kills. The CPU quota throttled the
service in 98.1–98.8% of its scheduling periods, so this profile leaves
little CPU headroom even at half real-time speed.

The warehouse exploration probe exercises live 3D mapping from 320 × 240
depth and upper panoramic LiDAR, frontier selection, trajectory planning,
clearance, and PX4 Offboard. A pass requires measured arrival, confirmed
Hold, landing, and disarm. The baseline uses a target of half real-time speed
and publishes the map every 0.63 simulated seconds.

| ROS CPU quota | ROS memory cap | Flights passed | Peak ROS memory | Observed outcome |
| ---: | ---: | ---: | ---: | --- |
| 1.0 | 768 MiB | 0 / 1 | — | Docker recorded an out-of-memory kill. |
| 1.0 | 1,024 MiB | 0 / 1 | 802.8 MiB | Map or localization freshness expired during frontier search. |
| 1.5 | 1,024 MiB | 0 / 1 | 804.3 MiB | Offboard started, then motion was inhibited before arrival. |
| **2.0** | **1,024 MiB** | **3 / 3** | **801.6–803.0 MiB** | Exploration to confirmed Hold took 17.66–27.50 s wall time at 0.499–0.501×. All flights landed and disarmed. |
| 2.0 | 2,048 MiB | 1 / 1 | 895.7 MiB | Arrival and landing confirmed. Exploration to Hold took 20.68 s wall time at 0.50×. |

### Exploration with a 1.0× simulation target

This comparison keeps the baseline sensor settings and map period, with
2 GiB RAM allocated to ROS. The observed rate covers the exploration attempt
and excludes takeoff and landing. A passing flight can still run below the
configured real-time target.

| ROS CPU quota | Flights passed | Observed rate | Peak ROS memory | Observed outcome |
| ---: | ---: | ---: | ---: | --- |
| 2.0 | 0 / 2 | 0.956–0.974× | 803.4–805.8 MiB | One attempt could not sustain authorization across map revisions. The other stopped before arrival after losing fresh navigation inputs. Both landed and disarmed. |
| 4.0 | 1 / 2 | 0.888–0.961× | 799.9–803.9 MiB | One flight landed after measured arrival. On the other flight, the supervisor reported a battery telemetry fault and PX4 reached Hold, landed, and disarmed. |
| 6.0 | 2 / 2 | 0.887× | 802.7–804.5 MiB | Both flights arrived, confirmed Hold, landed, and disarmed. CPU quota throttling occurred in 5.5–6.6% of scheduling periods. |

The two successful six-core runs processed the sensor stream at 0.887×.

The measurements use the `f326926` navigation code and Docker cgroup v2
on an AMD Ryzen 5 7535HS (x86-64). The CPU column is a time quota expressed
in logical-core equivalents. The memory cap covers the ROS container,
including its bridges and test probe, with swap disabled. Gazebo and PX4
SITL run in a separate container. The probe uses Gazebo odometry and the
depth/LiDAR profile. ARM performance, full-rate sensor processing, onboard
localization and camera-based detection still require separate measurements.

[Repeat the resource-limited test](simulation/README.md#profile-the-ros-service-under-resource-limits)

### Recorded sensor replay at 1.0×

A 26.052 s warehouse capture provides the same takeoff, hover and landing
inputs to each run. It contains 782 depth frames, 313 LiDAR clouds and 1,303
odometry samples. The isolated x86 container has 1 GiB RAM and runs the
ROS graph, the bag player and the probe. Playback uses the recorded simulation
clock. Candidate counts reflect populated trajectories; this benchmark
measures computation through planning without commanding a vehicle.

| ROS CPU quota | Fused map revisions per run | Revisions with trajectory candidates per run | Map acquisition age p95 | Peak memory |
| ---: | ---: | ---: | ---: | ---: |
| 1.0 | 38–39 | 0, 0 | 243–274 ms | 536 MiB |
| 2.0 | 38–39 | 0, 0 | 113–132 ms | 536 MiB |
| 3.0 | 40, 40 | 0, 0 | 108–128 ms | 535 MiB |
| 4.0 | 40–41 | 1, 3 | 100–136 ms | 536 MiB |

Each quota replayed the full capture twice at an observed rate between
0.994× and 1.000×. Two logical-core equivalents sustained mapping with
roughly half the p95 acquisition age of one core. In the baseline, four was
the lowest quota that produced a trajectory candidate in both runs.

After the frontier search optimization, the same capture produced a matched
candidate in both runs at **three logical-core equivalents**. The baseline
produced zero candidates at that quota. The two updated runs reached 1.000×
and fused 40 map revisions each. They proposed candidates on one and three
revisions, respectively. At two cores, both updated runs built fused maps and
yielded zero candidates. All baseline and updated replay runs returned zero
navigation permissions. Board selection and sustained navigation require
additional checks.

In follow-up PX4 SITL runs at half speed with the optimized code and a
two-core quota, motion was inhibited before arrival in both attempts after
the matching permission was lost or expired. PX4 logs show landing and
disarm in both cases. The matching baseline attempt stopped before flight
after the Micro XRCE-DDS agent crashed. The earlier three passing flights at
that quota remain a separate historical series. With four cores and 2 GiB,
the optimized stack completed one half-speed flight with measured arrival,
confirmed Hold, landing, and disarm.

[Record and replay the sensor input](simulation/README.md#replay-recorded-warehouse-sensors-without-gazebo)

### Renewing motion permission across map revisions

The planner can retain a live grant for the same trajectory when its goal,
map and permission arrive out of order. During revalidation, an independent
clearance reply for an older revision can trigger a retry within the existing
lease. A new lease still requires a matching clearance for the exact revision.

In the half-speed `priming-map` check, PX4 bound the renewed revision in
8.38 ms. A blocked revision inhibited setpoints in 5.54 ms with zero late
setpoints. PX4 confirmed Hold, landed, and disarmed. The separate
`planner-revalidate` run timed out on the PX4 Offboard service reply before
its map changes.

At two logical-core equivalents and 1 GiB RAM, the preliminary warehouse
series passed two of three runs. Neither of the two repeats on the final
build reached the goal. One ran past the previous lease during revalidation,
and the other reached no authorized frontier across two map revisions.

[Repeat the PX4 map-change tests](simulation/README.md#verify-map-revalidation-during-follow)

#### Timing the renewal stages

The opt-in trace uses the isolated container's monotonic clock. For the
two-core, 1 GiB warehouse profile at a 0.5× simulation target, the default
100 ms CPU quota period produced 24 completed renewals across two runs.
One flight reached the goal and landed. One stopped before arrival after
its inputs or permission became unavailable.

The four-core, 2 GiB reference flight passed and provided 21 renewals. Two
additional flights kept the two-core, 1 GiB budget and used a 20 ms CPU
quota period. Both stopped before reaching the goal. The trace recorded
61 renewals and one denial across those runs.

Each pair gives the median and maximum in milliseconds for completed
renewals. Adapter diagnostic timings were available for 58 of the 61
renewals at the 20 ms period.

| Stage | Two cores, 100 ms period | Four cores, 100 ms period | Two cores, 20 ms period |
| --- | ---: | ---: | ---: |
| Map callback entry to decode complete | 7.21 / 73.01 | 7.30 / 12.53 | 20.31 / 45.30 |
| First local trajectory check | 0.99 / 1.94 | 1.12 / 2.71 | 1.45 / 20.36 |
| Independent clearance request to response observed by supervisor | 4.50 / 74.47 | 3.78 / 7.13 | 32.49 / 61.67 |
| Map callback entry to renewed grant | 17.26 / 96.86 | 16.96 / 26.12 | 78.71 / 112.93 |
| Grant publication to adapter binding diagnostic observed by probe | 1.77 / 80.10 | 1.48 / 4.60 | 17.16 / 38.55 |

These are wall-clock intervals, including scheduling and transport. The
largest observed spikes were in map receipt processing, the service round
trip, and receipt of the adapter binding diagnostic. The first local geometry
check consistently stayed below 2 ms in the two-core baseline.
The shorter quota period increased median renewal latency in this sample.
In the recorded denial, the planner withdrew its candidate while the
supervisor still had about 99 ms on its previous steady-clock deadline.

[Repeat with stage tracing enabled](simulation/README.md#profile-the-ros-service-under-resource-limits)

#### Planner-side permission and localization timestamps

With planner tracing enabled, a rejected trajectory records the last
permission received by the planner alongside its local clocks and revisions.
In four warehouse runs with two logical-core equivalents, 1 GiB and a 20 ms
CPU quota period, one flight completed. The three recorded lease rejections
all followed an explicit denial and concerned trajectories other than the
one selected for flight. The one rejection with a captured reason reported
a candidate or map revision mismatch. A separate stop during motion followed
the planner rejecting the timestamp of a localization report.

A healthy localization report with timestamps ahead of the planner's ROS
clock is now held until the clock reaches them. The previous report remains
usable while its original freshness checks pass. An invalid report clears
the queued update immediately. Regression tests exercise future timestamps,
expiry of the previous report, and invalidation while an update is queued.
The updated build passed one warehouse flight with four logical-core
equivalents and 2 GiB. Neither of the two repeats with two cores, 1 GiB and
a 20 ms period reached the goal. The planner's recorded lease rejections
on the updated build again concerned other trajectories.

#### Adapter state when commands stop

The opt-in trace now captures the permission held by the adapter at
inhibition alongside the active trajectory, map revision and decision
timestamp. It includes a pending map permission when one was awaiting
binding. The trace distinguishes a planner withdrawal and a supervisor
denial from a stop detected during the adapter's periodic session check.

In the controlled `priming-map` scenario, the adapter captured a denial
that identified an occupied voxel in the stopping envelope. The test
observed the inhibition 6.28 ms after publishing the blocked revision,
with zero late setpoints. PX4 confirmed Hold, landed, and disarmed.
The controlled `motion` scenario captured a planner withdrawal with a
matching grant that still had 168 ms of ROS validity. The test observed
inhibition in 0.74 ms with zero late setpoints. PX4 again confirmed Hold,
landed, and disarmed.

With two logical cores, 1 GiB for ROS, and a 100 ms CPU quota period,
one of two warehouse runs reached the goal. The other stopped after
0.075 m of motion while exploration waited for a fresh map and confident
localization. At the stop the adapter still held a matching grant with
180 ms before its ROS expiry. The grant had arrived 82 ms before the
stop, within the 250 ms receipt timeout. PX4 landed and disarmed.

On the final build, a fresh run with the same limits reached its
observation pose after 0.266 m of motion at a real-time factor of 0.499.
ROS memory peaked at 804.4 MiB. The deliberate pause after arrival was
recorded as a planner withdrawal with 196 ms left on the matching
permission. PX4 confirmed Hold, landed, and disarmed.

[Repeat with adapter inhibition tracing](simulation/README.md#profile-the-ros-service-under-resource-limits)

#### Exploration input timing

The frontier explorer queues a healthy localization report when either of
its ROS timestamps is ahead of the explorer's clock. Until both timestamps
are current it uses the previous report within its original freshness
limits. An invalid report cancels the queued update. An automatic pause
identifies the affected input and distinguishes an invalid sample, a ROS
timestamp problem, a receipt timeout, and excessive pose uncertainty.

Controlled tests reproduced target withdrawal when either timestamp was
20 ms ahead of the explorer's clock. Both cases retain the same target
after the fix. The regression suite also verifies that the target is
withdrawn when the previous report expires or localization becomes invalid.
All 99 ROS regression tests passed.

Five warehouse runs used two logical-core equivalents, 1 GiB for ROS, and
a 0.5× simulation target. A pass required arrival, confirmed Hold,
landing, and disarm.

| CPU quota period | Flights passed | Observed simulation rate | Peak ROS memory |
| ---: | ---: | ---: | ---: |
| 100 ms | 1 / 3 | 0.496–0.500× | 801.7–846.7 MiB |
| 20 ms | 1 / 2 | 0.498× | 802.4–803.4 MiB |

Two unsuccessful runs stopped after the planner withdrew the active
trajectory, with 164 and 180 ms of ROS validity still left on the adapter's
matching permission. The explorer had acknowledged navigation in both runs.
The third unsuccessful run never started Offboard and reported vehicle
link loss while armed. All five runs landed and disarmed.

#### Planner trajectory withdrawals

The opt-in trace captures the planner's rejection reason when it
withdraws a candidate. It records the active and pending trajectory
identities, map and goal revisions, input ROS timestamps and the
planner's last permission. Match the trajectory identity and monotonic
timestamp to the adapter's inhibition event to identify the decision
behind a stop.

With two logical-core equivalents, 1 GiB for ROS, a 20 ms CPU quota
period, and a 0.5× simulation target, one of three warehouse runs reached
its observation pose. In that run, the planned pause produced a matched
planner and adapter event 18.4 ms apart. One unsuccessful run remained
in Hold with a vehicle-link fault. In the other, the supervisor stopped
motion after 0.066 m because the depth health report failed its freshness
check. The planner withdrew the same trajectory 477 ms after the adapter
had already stopped it. All three runs landed and disarmed.

#### Safety supervisor report timing

A controlled depth-health report 20 ms ahead of the supervisor's ROS
clock reproduced the same rejection message as the warehouse stop.
During navigation enforcement, the supervisor queues healthy reports up
to 50 ms ahead and checks them when ROS time catches up. The preceding
report keeps its original ROS and receipt deadlines. An unhealthy, stale,
or far-future report still withholds permission, and a clock reset
discards the queued reports. The supervisor distinguishes a report
timestamp ahead of ROS time, a stale timestamp, and a receipt timeout.

All 105 ROS regression tests passed, including the controlled reproduction,
the original permission deadlines, invalid reports, and clock reset.

With the same two-core, 1 GiB, 20 ms period, half-speed warehouse profile,
one of three runs reached its observation pose, confirmed Hold, and
landed. Peak ROS memory was 801.9–806.4 MiB. Both unsuccessful runs
recorded an exploration pause for a localization pose ahead of ROS time,
and in both runs the adapter returned PX4 to Hold. One landed and
disarmed. PX4 acknowledged the other landing command. The probe timed
out after 120 seconds while waiting for landing and disarm.

#### Exploration pose timing

A controlled test reproduced the target withdrawal with a valid pose
timestamp 20 ms ahead of the explorer's ROS clock. The explorer now
queues usable poses up to 50 ms ahead and applies them when its clock
reaches their timestamps. The previous pose keeps its original
freshness deadlines. An unusable pose clears the queue, as does a
clock reset.

All 111 ROS regression tests passed, including tests for the active
target, pose receipt timeout, frame, uncertainty and clock reset.

None of the three warehouse runs reached its observation pose with two
logical-core equivalents, 1 GiB for ROS, a 20 ms CPU quota period, and
a 0.5× simulation target. The mission traces contained no pause for an
early pose. Two adapters inhibited motion with a matching renewal issued
4 ms ahead of their ROS clocks. The third stopped after an explicit
supervisor denial, entered Hold, and timed out waiting for landing
confirmation.

#### PX4 permission renewal timing

The adapter keeps a valid renewal issued up to 50 ms ahead for the
currently bound trajectory and map revision until its ROS clock reaches
the issue timestamp. During that interval the previous grant can authorize
setpoints up to its original deadline. A denial clears the queued
renewal and the adapter inhibits the session. A change of trajectory or
map binding also clears the queue.

The regression tests reproduce the observed 4 ms offset and verify
the original deadline, immediate denial, and binding changes. All 114
ROS regression tests passed.

With the same two-core, 1 GiB, 20 ms CPU quota period and half-speed
warehouse profile, two of three runs reached their observation pose,
confirmed Hold, and landed. Peak ROS memory was 802.1–802.6 MiB. The
third run stayed in Hold because no frontier remained authorized
across two revisions, then landed and disarmed. Both successful flights
stopped at the planned exploration pause with a matching grant.

#### Bounded exploration paths

When a bounded search finds no useful viewpoint through voxel centers,
the explorer checks direct paths to reachable candidate centers within
the same distance limit. The entire swept envelope must be observed free
before the viewpoint enters the visibility ranking.

On a prepared 3D map at 0.4 m resolution, a 0.49 m direct path qualified
under the 0.60 m limit. An obstacle in that path prevented selection.
All 116 regression tests passed. The unrestricted search produced
identical results on 12 generated map and pose combinations, with a
median of 91.9 ms compared with 96.0 ms for the reference build in that
comparison.

![Two 3D views of the regression map. The free 0.49 m direct path is eligible, and the same path is rejected where it intersects an occupied voxel.](docs/media/bounded-frontier-shortcut.png)

With two logical-core equivalents, 1 GiB for ROS, a 20 ms CPU quota
period, and a 0.5× simulation target, two of three warehouse runs reached
their observation pose, confirmed Hold, and landed. Peak ROS memory was
801.2–805.1 MiB. The third found a goal and reached PX4 Offboard telemetry.
Its mode service response timed out before the adapter released motion,
and PX4 entered failsafe.

#### Missing Offboard acknowledgements

Two controlled checks ran in fresh isolated SITL instances. With the
first service reply held, one retry confirmed Offboard and allowed
movement. With both replies held, the adapter timed out with zero
trajectory setpoints, and PX4 entered autonomous recovery. Both
checks confirmed landing and disarm. The live-flight probe now
observes an ongoing automatic Land or Return through disarm.

The adapter schedules its single retry at 500 ms or halfway through
the command timeout, whichever comes first. The retry requires fresh
Offboard telemetry and a valid permission.

| Controlled condition | Time from send to retry | Result |
| --- | ---: | --- |
| First reply held, updated adapter | 550.20 ms | Offboard confirmed at 600.56 ms. First setpoint at 601.51 ms. |
| Both replies held, original adapter | 2,048.79 ms | Timeout at 4,048.85 ms, zero trajectory setpoints, landing and disarm. |
| Both replies held, updated adapter | 549.67 ms | Timeout at 4,049.68 ms, zero trajectory setpoints, landing and disarm. |

These are wall times at the probe in isolated `open` SITL instances.
The original adapter also retried when only the first reply was held.
The retry's service response timed out in that run. All 116 ROS
regression tests passed on the updated build.

The updated adapter also completed a warehouse run with two logical-core
equivalents, 1 GiB for ROS, a 20 ms CPU quota period, and a 0.5× simulation
target. The probe measured arrival after 0.211 m of motion, confirmed
Hold, and observed landing and disarm. Peak ROS memory was 804.9 MiB.

[Run the acknowledgement checks](simulation/README.md#verify-missing-offboard-acknowledgements)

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
| Camera and LiDAR processing | Projects calibrated depth into optical XYZ and transforms filtered LiDAR returns at acquisition time. The simulator offers forward and panoramic scan profiles. |
| Gazebo Harmonic | Seven forest layouts and an indoor warehouse run the X500 with live RGB, depth, LiDAR, IMU and ground-truth odometry. |
| 3D mapping | Fuses depth and optional LiDAR into a sparse occupancy map. C++ integrates hits and free-space rays and builds map products for ROS and RViz. |
| Static collision checks | Evaluates the entire padded vehicle sweep against the latest fresh occupancy revision and rejects occupied, unknown or exterior space. |
| Frontier exploration | Groups boundaries with unknown space and ranks reachable observation poses by expected visibility, travel distance and turn angle. Checks the preview against known free space and reports mission progress. |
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

## Development status

ForestPilot is a **pre-release simulation prototype**. Phase 10 acceptance
passed for isolated PX4 SITL. The X500 has followed prepared 3D forest
routes and completed a short autonomous exploration leg using a live map
in the warehouse.

| Workstream | Status |
| --- | --- |
| Phase 11 · Visualization | RViz pose, occupancy, and frontier views have been exercised. The complete navigation display is still in progress. |
| Phases 12–13 · Testing and performance | Automated tests and repeatable SITL checks are available. Coverage across environments, timing under load, and the compute budget at sensor rate are still being verified. |
| Phase 14 · Hardware transition | Bench requirements are documented. ARM profiling, onboard localization, hardware-in-the-loop, and physical flight verification are pending. |
| Target following | The simulated follower accepts a selected external position track. Onboard person and vehicle detection, identity tracking, and sustained follow using a live map are pending. |

[Development checklist](TODO.md) · [Try the follow mode](simulation/README.md#follow-a-selected-track) ·
[Hardware verification requirements](docs/hardware/hardware-requirements.md)

## License

ForestPilot is distributed under the [MIT License](LICENSE).
