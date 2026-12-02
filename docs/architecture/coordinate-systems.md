# Coordinate systems

Use right-handed ROS frames and SI units. Positions and distances are in
metres, angular values in radians and rotations as normalized quaternions.

| Frame | Convention | Authority |
| --- | --- | --- |
| `map` | Mission-local ENU convention, with positive Z up. | Localization owns `map → odom` and accounts for global corrections. |
| `odom` | Locally continuous ENU-aligned navigation frame. | Localization owns `odom → base_link`. |
| `base_link` | Vehicle body frame, front-left-up (FLU). | Localization supplies its pose. |
| Sensor frame | Measured extrinsic relative to the vehicle. | Vehicle description or calibrated static TF. |
| `*_optical_frame` | Image axes, X right, Y down, Z forward. | Static camera-to-optical transform. |

The forest simulator publishes static transforms from `base_link` to the
following sensor frames. All translation components are in metres in the
body's front-left-up axes.

| Frame | Mount in `base_link` | Axes |
| --- | --- | --- |
| `imu_link` | `(0, 0, 0)` | Front, left, up |
| `lidar_link` | `(0.16, 0, 0.34)` | Front, left, up |
| `oakd_optical_frame` | `(0.13233, 0, 0.26078)` | Right, down, forward |

The Oak-D Lite simulated RGB and depth lenses share an origin. From that
origin an optical vector `(x, y, z)` becomes `(z, -x, -y)` in body axes.
Use the calibrated transforms and frame IDs supplied by drivers for a
physical vehicle. [Simulated sensor topics](../../simulation/README.md#px4-x500-in-a-forest)

The simulated odometry origin is the vehicle's starting pose. The
localization monitor uses each accepted odometry stamp for `odom → base_link`,
so the sensor mounts can be resolved relative to `odom` at observation time.
The simulation, local occupancy grid and RViz use `odom` as their fixed
frame. A future globally referenced estimator may add `map → odom`.
TF frame identifiers are unprefixed for one instance. A multi-instance
configuration needs unique TF identifiers and consistent topic scoping.
[Estimator transform ownership](../decisions/ADR-004-localization-sources.md)

Convert world coordinates from ENU to PX4 north-east-down as
`(north, east, down) = (y, x, -z)` after aligning origins and headings.
Convert body coordinates from FLU to PX4 front-right-down as
`(front, right, down) = (x, -y, -z)`. Convert attitudes by composing the
world and body basis rotations. World and body vector conversions apply to
their respective frames, including velocities. Test basis vectors, nontrivial
attitudes, covariance rotation and inverse conversions.

Use the acquisition timestamp for TF and observation alignment. In
simulation, nodes that process ROS data use the same `/clock` epoch. A clock
jump or reset invalidates buffered data and execution permission. Timeouts
for a stopped ROS clock or lost vehicle connection also need a monotonic
clock. Track PX4 time separately until the adapter has valid synchronization.
Check `health/localization` and the acquisition age before using a cached
transform or RViz's last rendered pose.

The opt-in SITL adapter estimates the translation and horizontal rotation
between the two local frames in a stationary Hold. It then compares new
estimates and PX4 reset counters to that alignment before using it.
[SITL Offboard decision](../decisions/ADR-009-sitl-offboard.md)

- [ROS REP 103 coordinate conventions](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst)
- [ROS REP 105 mobile platform frames](https://github.com/ros-infrastructure/rep/blob/master/rep-0105.rst)
