# ADR-003 · Initial occupancy representation

**Status** — Implemented for the simulation baseline.

## Decision

Use a bounded sparse 3D voxel grid in the configured mapping frame. The
forest profile uses continuous `odom`. Its default cell size is 0.4 m, with
90 × 90 × 25 cells and lower corner `(-18, -18, -2)` m. Frame, resolution,
origin and dimensions are startup parameters. Bounds are half-open in each
axis. Explicit entries represent observed free or occupied voxels, and
absent in-bounds entries represent unknown voxels. Report out-of-bounds
queries independently.

Use calibrated depth points for the initial mapper. Transform the camera
origin and its finite depth hits at the acquisition time. Mark all in-bounds
hit cells occupied before traversing a bounded sample of rays. A ray marks
only cells it crosses before its endpoint, known occupied cells stop ray
updates, and hits outside the grid contribute traversal within its limits.
Invalid and missing measurements contribute no evidence. Keep occupied cells
until a map reset. Free cells describe ray evidence at the configured
resolution. Vehicle clearance is evaluated separately in a later phase.
[Voxel traversal paper](https://www.eecs.yorku.ca/~amana/research/grid.pdf)

An optional LiDAR stream uses the raw cloud in the calibrated acquisition
frame. Each stream has its own queue and ray budget. Require recent
localization and a transform for each cloud's acquisition time. Mark all
hits from the accepted batch before tracing free rays from the corresponding
sensor origins. The revision is stamped with the newest integrated cloud.
LiDAR returns at the configured maximum range contribute no evidence.

The mapper transforms and filters sensor endpoints in Python. Its C++
module reads contiguous float64 buffers, adds distinct occupied hits to
the sparse dictionary, then traverses the selected free-space rays. It
stops each ray at the first occupied cell and follows the frontier
iterator's rules for ties, bounds and positive-length crossings.
[Traversal measurements](../development-environment.md#voxel-ray-traversal-timing)

Publish one coherent map revision per accepted batch. A backwards
ROS clock jump clears the grid and publishes an empty revision, stamped at
the new clock time. Consumers use the acquisition stamp and revision to
reject expired or superseded maps. Revisions use an increasing wall-time
identity so that repeated observations and ordinary mapper restarts receive
distinct identifiers. [Clearance design](ADR-005-swept-voxel-clearance.md)

The C++ transport caches native ROS message payloads while the voxel states
match. When cells change, it rebuilds the ordered occupancy list, marker
groups and horizontal slice. Each publication carries the current header.
The transport serializes through ROS type support and supplies the bytes to
the existing typed publishers. A reset issues marker deletions and an
unknown slice with the empty occupancy revision.
[Transport measurements](../development-environment.md#native-occupancy-transport)
[ROS serialization](https://github.com/ros2/rclcpp/blob/jazzy/rclcpp/include/rclcpp/serialization.hpp)
[ROS publisher](https://github.com/ros2/rclpy/blob/jazzy/rclpy/rclpy/publisher.py)

## Alternatives and follow-up

A dense grid simplifies indexing but consumes memory for every voxel in the
configured volume. An octree, such as OctoMap, can compress large uniform
regions and provide probabilistic updates, but adds an integration dependency
and more configuration. Use the sparse grid for deterministic early tests.
Use the recorded memory and update latency as the simulation baseline
when revisiting the representation or adding evidence-based obstacle clearing.
[Mapping verification](../development-environment.md#phase-5-verification-record)
