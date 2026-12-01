# ADR-005 · Continuous clearance against occupancy voxels

**Status** — Implemented for static occupancy in simulation.

## Decision

Treat each occupied voxel as a solid axis-aligned box in the occupancy
snapshot frame. Verify every straight segment between consecutive candidate
positions. Use closed intersection intervals so touching a voxel face, edge
or corner counts as contact. For point queries use a zero-width sweep. For
vehicle checks expand each voxel by the configured vehicle half-width and
test the centre trajectory against that expanded box. This construction
covers every attitude of the padded vehicle envelope.
[Segment and box slab algorithm](https://www.r-5.org/files/books/computers/algo-list/realtime-3d/Christer%20Ericson-Real-Time%20Collision%20Detection-EN.pdf#page=219)

The simulated X500 uses a body-centred `0.66 × 0.66 × 0.72 m` box based on
the model's propeller sweep, legs and sensor mounts. Enclose its possible
rotations using half the box diagonal, then add 0.10 m safety margin and
0.05 m uncertainty allowance. The resulting axis-aligned sweep has a
half-width of about 0.739 m. These are simulation settings. The cube can
reject passages where a tighter orientation-aware model might fit. The
uncertainty allowance is configurable and represents positional and sensing
error beyond the full voxel size. Measure the physical envelope and validate
the allowances before any hardware use.

Require the entire envelope to stay within the map and every touched cell
to be observed free. An occupied intersection is reported even if earlier
voxels were unknown. A map-boundary contact or exhausted verification
budget terminates checking immediately. The default limits are 512 path
points and 200,000 voxel queries per candidate. An exhausted budget yields
`INVALID_CANDIDATE`. A route through unknown cells yields `UNKNOWN`.

## Service and lifecycle

The safety package serves `safety/check_clearance` independently of
trajectory generation. It uses the newest map for its configured frame,
requires both acquisition and receipt freshness, and checks only the
candidate's referenced revision. Duplicate map delivery cannot refresh the
receipt deadline. A backwards ROS clock jump drops the cached snapshot.
Empty reset revisions leave the map unavailable until observations resume.

The map uses opaque, increasing revisions seeded from wall-clock nanoseconds
to distinguish successive snapshots and ordinary mapper restarts. The
snapshot stamp continues to represent the ROS acquisition time. The response
echoes `trajectory_id`, identifies the current `map_revision` and records
the check time. Allocate a new trajectory ID when any candidate content
changes. Diagnostics identify the result, reason, voxel checks and envelope
dimensions.

The result describes the static geometry of the submitted straight segments.
Motion limits, stopping distance and any different interpolation must be
validated before admission. Moving-object tracking and prediction remain
future work. The separate permission predicate checks freshness and scope
before any future execution path can use a `CLEAR` result.
