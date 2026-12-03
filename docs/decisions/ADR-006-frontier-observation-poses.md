# ADR-006 · Frontier observation poses and mission state

**Status** — Implemented for target selection and geometric preview.

## Frontier and viewpoint selection

Use the six face neighbours of each observed free voxel to identify the
boundary with unknown in-bounds cells. Group adjacent frontier voxels with
the same six-connected topology and calculate each group's centroid. The
default minimum group has two cells. The map exterior has its own state.
[Frontier-based exploration paper](https://www.robotfrontier.com/papers/cira97.pdf)

Use observation poses set back into known free space. A six-connected search
from an envelope-safe start gives reachable voxel centres and a geometric
travel distance. Each centre must fit the padded vehicle cube. Join the
actual start to its first centre and recheck the complete preview with the
static swept-volume checker. Standoff, path and turn envelope all remain in
observed free space. [Swept-volume rules](ADR-005-swept-voxel-clearance.md)

Aim the simulated camera at a frontier centroid. The viewpoint score uses
the distinct unknown face neighbours of visible frontier samples divided by
`1 + travel_distance_m + heading_cost_m_per_rad × turn_angle_rad`.
The turn angle is the shortest rotation from the measured heading. The cost
defaults to 1 m per radian. Use zero to rank by visibility and travel alone.
The viewing model uses the configured X500 camera offset, yaw, horizontal
and vertical field of view, and 8 m default range.
A voxel traversal checks the sightline to each sampled frontier cell through
known free space. This score estimates how much the next view could reveal.
The explorer reuses frontier groups from the current occupancy snapshot.
Each search still evaluates reachability and swept clearance from the
latest accepted pose.

Reject stale inputs and covariance above the profile's standard-deviation
limits. The defaults are 0.25 m position and 0.35 rad attitude. For search
and route checks, inflate the body by the greater of the 0.05 m uncertainty
allowance and twice the largest position-axis standard deviation in addition
to the configured safety margin. Configuration also bounds graph exploration,
frontier groups, viewpoint comparisons and visibility samples. These limits
can leave a group without a verified observation pose. A graph search is
used for reachability and a geometric preview. Phase 8 adds the mission
planner and timed trajectories.

New map revisions trigger re-evaluation. Keep the target ID when the refreshed
selection has the same position and yaw. Bind the target to the new revision
and give its preview the same publication stamp. While a target is selected
or being followed, prefer the existing pose while it remains reachable and
still sees a frontier. The optional `max_observation_distance_m` parameter
limits travel along the preview path from the current pose. A value of zero
disables the limit. Withdraw goals when their view or route fails validation.
Reached or reported-blocked observation cells are excluded until the
occupancy contents change.

With a positive travel limit, a consumer can reserve a selected short
leg by reporting `STARTED`. Subsequent snapshots can keep the same target
position and heading if the remaining direct route fits the limit and its
entire padded sweep is still observed free. This continuity keeps a short
approach consistent while its frontier changes as observations arrive.
For bounded legs, a new map dispatches a check of the selected goal as
soon as its inputs are ready, including while the leg awaits navigation
feedback. The periodic watchdog continues to check freshness and pauses
navigation when required.
If the sweep fails, normal frontier selection and withdrawal rules apply.
The timed planner and independent clearance continue to check each exact
candidate and occupancy revision.

## Mission lifecycle

| State | Legal successors |
| --- | --- |
| `IDLE` | `INITIALIZING` |
| `INITIALIZING` | `EXPLORING`, `PAUSED`, `FAILED`, `ABORTED` |
| `EXPLORING` | `TARGET_SELECTED`, `COMPLETED`, `PAUSED`, `FAILED`, `ABORTED` |
| `TARGET_SELECTED` | `NAVIGATING`, `REPLANNING`, `PAUSED`, `FAILED`, `ABORTED` |
| `NAVIGATING` | `EXPLORING`, `REPLANNING`, `PAUSED`, `FAILED`, `ABORTED` |
| `REPLANNING` | `EXPLORING`, `TARGET_SELECTED`, `PAUSED`, `FAILED`, `ABORTED` |
| `PAUSED` | `INITIALIZING`, `FAILED`, `ABORTED` |
| `COMPLETED`, `FAILED`, `ABORTED` | `IDLE` |

`exploration/start`, `pause`, `abort` and `reset` are `std_srvs/Trigger`
services. Start requires fresh map and localization before exploration.
An operator pause requires an explicit start to resume. An input fault
clears the target and can resume through initialization on recovery. A
backwards ROS clock jump clears the cached inputs and target.

`ExplorationFeedback` is accepted for the current target ID and map revision
with a fresh stamp. `STARTED` enters navigation. `REACHED` starts a new
search after position and yaw agree with the selected pose. `BLOCKED`
discards the pose and replans. These events track an external consumer.
The exploration node publishes goals and geometric previews.

Complete only when the entire bounded map has been observed. An unknown
region may lack a reachable viewpoint due to disconnection, occlusion,
an insufficient free envelope or search limits. When valid inputs persist,
the stagnation timer detects an unproductive search or navigation without
progress. Progress comes from first observations, reducing the distance to
an active goal or confirming an arrival. The timer starts on valid input and
restarts after an input pause. Terminal states publish a retained mission summary
with elapsed time, observations, targets, replans and the terminal reason.
