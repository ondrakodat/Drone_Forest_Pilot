# ADR-007 — Known-free paths and bounded local trajectories

Status: Accepted

## Context

Frontier exploration publishes a stamped observation goal for an occupancy
revision. Its preview supports goal selection. The planning package needs a
travel route and a timed candidate that describe the current localization
and fit a bounded amount of observed space.

## Decision

- Search the latest fresh occupancy snapshot. Use a straight route when its
  full sweep is known free. Otherwise use A* over six face neighbors with
  unit edge costs in voxels and a Manhattan heuristic. Check the continuous
  padded sweep on every accepted edge, including the connections from the
  true endpoints to their voxel centers. Bound both expanded cells and
  voxel checks and preserve the true endpoints in the output.
- Read the measured linear twist in the odometry child frame. Rotate it
  into the map frame using the normalized pose. The initial local segment
  reduces this velocity continuously to zero. Reject the candidate when
  this stopping segment exceeds the local region or its sweep leaves known
  free space. Plan from the stopping point for a moving vehicle.
- Use a local region bounded by travel distance measured from the current
  position. Try the farthest waypoint along that portion of the route,
  then closer ones when a shortcut is blocked or exceeds the sample budget.
  Time the chosen straight leg with a quintic position profile between
  resting endpoints. Its duration bounds linear speed and acceleration.
  Keep attitude on intermediate legs. At the final goal, interpolate
  attitude along the shortest quaternion arc with an angular speed limit.
- Validate the candidate's identity, timestamps, motion samples and full
  padded sweep before publishing. The envelope includes configured vehicle
  dimensions, margin and the greater of configured uncertainty or twice
  the largest positional standard deviation. Known-free coverage comes
  from the occupancy map's registered observations.
- Publish a replacement on a relevant map, goal, pose or velocity change.
  Clear the candidate when inputs expire, the goal is withdrawn or the ROS
  clock resets. The candidate ID and map revision tie the proposal to the
  independent clearance request.
- Dispatch the first matching map and goal pair when either input arrives.
  Limit this immediate dispatch to once per revision and at most once per
  configured planning interval. Restart the periodic timer after a dispatch
  so it can continue reevaluating pose, velocity, input freshness and
  trajectory handoff.
- While map revalidation is enabled, preserve the current trajectory when
  its target update arrives before the corresponding map. If the supervisor
  grants a live lease for that trajectory on a newer revision, the planner
  can record the granted revision even when it skipped that occupancy sample.
  A successor still requires a matching local map, goal, and live lease.
- A valid localization report can arrive before the planner's ROS clock
  reaches its timestamps. Keep it pending until both timestamps become
  current. Continue using the prior report only while its original freshness
  checks pass. An invalid report immediately supersedes earlier reports and
  clears any pending update.

## Consequences

The local candidate ends at rest and covers a short portion of the global
route. The planner publishes proposals only. Execution authorization and
hardware-specific motion remain at the safety and vehicle adapter boundary.
Moving obstacles, angular acceleration and jerk constraints require further
work before using these trajectories as commands. The separate clearance
service uses the same geometry with its own map subscription and freshness
checks. See [ADR-005](ADR-005-swept-voxel-clearance.md).
