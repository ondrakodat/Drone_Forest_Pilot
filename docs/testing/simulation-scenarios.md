# Simulation scenarios

## Forest layouts

Each layout keeps the X500's starting pose at `(0, 0, 0.25)` metres with
zero roll, pitch and yaw. The generator uses fixed coordinates, so a layout
at the same Git revision produces the same SDF without a random seed.
Trunks, branches, ground and smaller obstacles have collision geometry.
[Scenario coordinates](../../simulation/scenarios/forest.json)

| `FOREST_SCENARIO` | Layout | Future navigation check |
| --- | --- | --- |
| `open` | 4 trees and 1 low obstacle | Retain unknown cells outside the sensor field of view. |
| `medium` | 10 trees and 2 obstacles | Replan as branches and closely spaced trees become observable. |
| `dense` | 20 trees and 3 obstacles | Preserve clearance and report when no reachable candidate meets navigation constraints. |
| `narrow_passage` | 8 trees in two uneven rows and 1 obstacle | Accept the route only when the swept vehicle volume and uncertainty margins fit. |
| `isolated_tree` | 1 tree ahead of the start | Observe a single obstacle and select a reachable exploration goal. |
| `cluster` | 5 closely spaced trees and 1 obstacle | Distinguish adjoining trunks and retain unknown cells behind them. |
| `complex` | 11 trees and 5 obstacles at different heights | Retain obstacles at multiple heights and fail safely in occluded corridors. |

Phase 2 checks startup and sensor publication with the vehicle disarmed.
Record the Git revision, sensor settings and expected traversable areas
alongside future navigation test results.

## Indoor warehouse

Select `warehouse` to run the same X500 sensors and navigation interfaces
inside an enclosed hall with a ceiling, shelf rows and an obstacle in the
main aisle. The disarmed Gazebo checks exercise live voxel mapping, RViz
products and independent rejection of a path through occupied geometry.
[Warehouse coordinates](../../simulation/scenarios/indoor.json)

## Prepared flight course

Select `flight_course` for an 8 × 6 × 5 m indoor layout with climbing and
descending paths and a beam suspended above the north approach. The test
fixture converts the same collision boxes that Gazebo uses into a 0.20 m
occupancy grid. The beam occupies the band from Z = 3.80 m to Z = 4.20 m.
The low and high north paths share their XY endpoint and test clearance
at different elevations. Gazebo odometry supplies the measured XYZ
positions. The runner exercises the course from its prepared map.
[Course coordinates and checkpoints](../../simulation/scenarios/flight_course.json) ·
[Run the course](../../simulation/README.md#fly-the-prepared-test-course)

## Prepared forest routes

`forest_slalom` curves around a clearing and turns back toward the
start area. `forest_switchback` climbs toward the east side of a second
forest layout and turns southwest around its tree line. Both use a
prepared 0.40 m voxel grid. The grid encloses each trunk and angled
branch conservatively using the same geometry that generates the Gazebo
collision shapes.
[Run the forest routes](../../simulation/README.md#fly-the-prepared-forest-routes)

## Fault scenarios

| Scenario | Expected check |
| --- | --- |
| Sensor dropout or invalid depth | Reject stale or invalid input, preserve occupied cells and withdraw motion permission on required-sensor loss. |
| Localization degradation or clock reset | Reject unaligned observations and invalidate navigation until pose and time are revalidated. |
| Communication loss | Record adapter timeout, permission expiry and the independently observed PX4 failsafe behavior. |

Record the injection timing and simulation configuration with fault results
so changes can be compared across planner versions.
