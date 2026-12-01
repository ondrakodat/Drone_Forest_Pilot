# Simulation scenarios

The forest scenarios below are planned. Record each world's revision, random
seed when applicable, spawn pose, sensor settings, expected traversable
areas and fault injection timing. The Phase 0 PX4 startup check uses the
upstream X500 in the default Gazebo world.

| Scenario | Expected check |
| --- | --- |
| Open area and isolated tree | Observe free space with a single obstacle and select a reachable exploration goal. |
| Sparse forest | Explore around irregularly spaced trunks and retain unknown cells outside sensor coverage. |
| Medium-density forest | Replan as branches and closely spaced trees become observable. |
| Dense forest | Preserve clearance and report when no reachable candidate meets navigation constraints. |
| Narrow passage | Accept the route only when the swept vehicle volume and uncertainty margins fit. |
| Complex obstacle layout | Retain obstacles at multiple heights and fail safely in dead ends or occluded corridors. |
| Sensor dropout or invalid depth | Reject stale or invalid input, preserve occupied cells and withdraw motion permission on required-sensor loss. |
| Localization degradation or clock reset | Reject unaligned observations and invalidate navigation until pose and time are revalidated. |
| Communication loss | Record adapter timeout, permission expiry and the independently observed PX4 failsafe behavior. |

Record the acceptance checks with the simulation configuration so changes can
be compared across planner versions.
