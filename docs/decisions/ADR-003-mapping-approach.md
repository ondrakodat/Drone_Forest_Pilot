# ADR-003 · Initial occupancy representation

**Status** — Accepted for the design baseline.

## Decision

Use a bounded sparse 3D voxel grid in the map frame. Keep the resolution and
axis-aligned bounds configurable. Explicit entries represent observed free
or occupied voxels, and absent in-bounds entries represent unknown voxels.
Report out-of-bounds queries separately so the planner can reject them.

For each depth or LiDAR hit with valid range, pose and transform, use the
sensor origin and hit in the map frame. Mark traversed cells before the hit
as free unless they already contain an obstacle. Mark the hit cell occupied.
Invalid or missing measurements contribute no free-space evidence. Keep
occupied cells until a map reset in the first implementation. This preserves
obstacles at the cost of retaining false positives and moved objects.

Publish a coherent map revision with each snapshot. Consumers can verify
which map version supported a proposal or safety decision.

## Alternatives and follow-up

A dense grid simplifies indexing but consumes memory for every voxel in the
configured volume. An octree, such as OctoMap, can compress large uniform
regions and provide probabilistic updates, but adds an integration dependency
and more configuration. Use the sparse grid for deterministic early tests.
Measure memory and update latency using the same simulated scenes before
revisiting the representation or adding evidence-based obstacle clearing.
