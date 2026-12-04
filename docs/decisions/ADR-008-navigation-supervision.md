# ADR-008 — Short-lived navigation permission and safe response requests

Status: Accepted

## Context

The planner refreshes candidates as localization and occupancy change. The
vehicle adapter needs a separate authority that can refuse or withdraw
permission when an input, report or matching independent clearance expires.

## Decision

- Keep input-only monitoring as the minimal core. With
  `safety_navigation:=true`, require IMU, localization and depth health by
  default. Also check fresh odometry, occupied/free map evidence, planner
  state, normalized vehicle mode and link status. Use the same ROS clock for
  simulated producers and enforce receipt deadlines on a monotonic clock.
- Validate geometry, identity, timestamps and motion limits. Match a new
  candidate's start to the measured pose and velocity. In confirmed
  Offboard with a live lease for the exact candidate and map revision,
  compare odometry with the time-matched setpoint using the same error
  limits. Check the stopping envelope, the connection to the reference
  point and the candidate sweep with localization uncertainty included.
  Require the separate clearance service to confirm the candidate ID and
  map revision.
- Publish `NavigationPermission` on `safety/navigation_permission` each
  cycle. A positive lease applies only to the named candidate and revision.
  Its expiry cannot exceed the configured lease, source deadlines,
  candidate end or independent clearance freshness. The consumer must
  enforce both the ROS expiry and its own monotonic receipt watchdog.
- During enabled map revalidation, an unavailable response that names the
  same trajectory and an older positive map revision can be retried on the
  next supervisor check. The previous lease keeps its original deadline.
  The new revision requires a matching independent `CLEAR` before the
  supervisor can issue a new lease.
- Monitor `sensor_msgs/BatteryState` on `vehicle/battery`. Initially a
  battery source is optional unless `require_battery` is set. Once valid
  telemetry is observed, expired or invalid battery data inhibits
  navigation. Low charge inhibits motion. A critical report while last
  known armed latches an emergency.
- Publish a bounded `SafeResponseRequest` on `safety/safe_response` only
  while linked, armed and reporting Offboard outside autopilot failsafe.
  The normal configured response is Hold and the emergency response is
  Land. A confirmed exit from Offboard includes disarm, Hold, Land, Return
  or operator takeover in Manual. Lack of confirmation before the normal
  request deadline latches an emergency. Loss of communication while last
  known armed also latches an emergency. The flight controller retains
  responsibility during link loss and autopilot failsafe.
- Latch emergency until `safety/reset_emergency` is called with fresh
  vehicle confirmation of exit from Offboard and no severe fault present.
  Require a continuous healthy dwell and a fresh positive clearance
  before a lease can be restored.

## Consequences

Checks and state transitions are reproducible without the planner or an
armed aircraft. Phase 9 requests carry an identity and deadline. Adapter
delivery of those requests, autopilot acknowledgement and tracking the
timed trajectory during motion are Phase 10 integration work.
