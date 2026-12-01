# ADR-002 · Navigation architecture

**Status** — Accepted for the design baseline.

## Context

Simulation is the first deployment target. Navigation should also remain
testable with recorded or synthetic inputs and reusable with physical
sensors after validation.

## Decision

Define separate ROS 2 packages for sensor validation, localization, mapping,
exploration, planning and safety. Use standard stamped messages where their
semantics fit. Place Gazebo integration and PX4 protocol translation in
separate adapter packages. Keep algorithms callable without ROS 2 where doing
so helps deterministic testing.

Use frontier-based exploration to propose goals in observed free space.
Start global route search with 3D A*. Treat each resulting path as a
geometric proposal. Local planning and independent validation establish
whether a time-parameterized candidate can be authorized. The vehicle
adapter enforces permission expiry and the flight controller retains final
authority over failsafes.

## Consequences

Explicit interfaces add integration and timestamp handling work. They also
allow core components to run against test fixtures and enable fault tests
without a vehicle. Offboard behavior depends on an independently verified
safety and adapter boundary.

See the [package graph](../architecture/ros2-packages.md) and
[data flow](../architecture/data-flow.md) for the initial contracts.
