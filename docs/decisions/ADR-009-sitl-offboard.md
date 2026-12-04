# ADR-009 — Lease-gated PX4 Offboard in simulation

Status: Accepted

## Context

PX4 must receive a heartbeat before it can enter Offboard. The adapter can
publish actual setpoints after PX4 enters that flight mode. ForestPilot
also requires a short-lived navigation lease scoped to one trajectory and
occupancy revision.

## Decision

- Run the command adapter only in the opt-in Gazebo/PX4 SITL profile. The
  Compose network stays on loopback. A call to `vehicle/start_offboard`
  requires a fresh matching lease, fresh telemetry and an already airborne,
  stationary X500 in Hold. The adapter leaves arming and takeoff to the
  operator or the isolated test fixture.
- Send a position-control heartbeat during priming. Request Offboard
  through the paired `/fmu/vehicle_command` service only with a current
  lease. Stream positions only after the service acknowledgement and
  matching PX4 mode telemetry. Sample the cleared straight segments at
  the current ROS time. Send position and heading setpoints in PX4 NED.
- The prepared forest tests enable `velocity_feedforward`. The C++ adapter
  interpolates the cleared candidate's velocity, rotates it into PX4 NED
  and sends it alongside the position setpoint. PX4 applies this velocity
  to its position controller as feed-forward.
  [PX4 multicopter Offboard setpoints](https://docs.px4.io/v1.18/en/flight_modes/offboard)
- Align the locally continuous ROS ENU frame with PX4's local NED
  position and heading while stationary. Check alignment against both live
  positions during execution. Estimator resets, invalid positioning or
  excessive tracking error stop the stream and require a new explicit start.
- Use Gazebo time for ROS and PX4 in the SITL profile with uXRCE-DDS
  time translation disabled. Use monotonic receive
  deadlines in addition to stamped lease, telemetry and command deadlines.
  Renew the supervisor's clearance before its earliest deadline on either
  clock so slower real-time simulation does not create periodic lease gaps.
- Stop the setpoint and heartbeat stream on revocation, expired permission,
  stale positioning, lost telemetry or operator mode change. Translate a
  fresh, scoped Hold or Land request while this adapter owns Offboard.
  Report the acknowledgement and observed mode separately. If contact is
  lost, PX4 handles the absence of the Offboard heartbeat using its own
  failsafe configuration.
- Run the 50 ms Offboard loop and its local watchdog in C++ with
  `rclcpp`. Validate and cache up to 512 samples when a candidate arrives.
  Sample that fixed buffer from the timer. Verify explicit withdrawals in
  the receiving callbacks and expire permissions using both clocks. The
  Python safety supervisor remains the independent source of permission.
- Enable same-revision handoff explicitly with `allow_handoff` on the
  supervisor and adapter. Send one higher-ID candidate on
  `planning/successor` while the incumbent remains authorized. The
  supervisor checks the proposal and its connection to the outgoing
  setpoint, then obtains independent clearance in a separate request.
  The adapter activates the staged trajectory only while both exact
  leases are current and the interpolated position, heading and velocity
  differ by at most 0.1 m, 0.1 rad and 0.2 m/s respectively.
- Enable map revalidation separately with `allow_map_revalidation` on the
  planner, supervisor and adapter. The supervisor checks the stopping and
  full trajectory envelopes on the new snapshot and requests independent
  clearance for that exact revision. It sends no lease extension while it
  waits. An obstructed path, other input fault or expired prior lease
  revokes authority. A successful check changes only the bound map revision
  and preserves the candidate identity, samples and timing. The supervisor
  checks the independent reply on receipt. The adapter can accept the new
  binding in armed Hold or owned Offboard while the previous lease is
  still valid. This includes Offboard telemetry received ahead of the
  associated pending command reply. Trajectory setpoints require both the
  successful reply and matching mode telemetry. Renewing a grant or binding
  a cleared revision requires a later ROS stamp. Repeated samples at the
  same sim time leave the original steady-clock deadline in effect.
- Halfway through the command window, retry an unanswered Offboard request
  once if PX4 already reports owned Offboard and the same session still has
  fresh permission. Accept the paired reply from either request within the
  original deadline. A lost pair of replies still inhibits setpoints.

## Consequences

The controlled integration fixture uses a bounded observed corridor in the
open Gazebo forest. It supplies a stable test map and a short trajectory to
exercise the safety-to-PX4 path with real simulated odometry and telemetry.
Forest exploration remains subject to each new map revision and fresh
clearance. Hardware commands and moving-vehicle replanning in changing
forests require separate verification.

A successor proposal is a candidate ready for independent evaluation. Keep
the incumbent planner status current until the supervisor first grants the
successor a lease. Then publish status for the successor ID. The supervisor
can use the fresh proposal to cover this short message transition. An
explicit planner rejection or withdrawal still stops execution. An empty
message on `planning/successor` cancels a staged proposal. Use increasing
identities across the normal and successor channels.
[Handoff fixture](../../simulation/README.md#verify-trajectory-handoff-in-px4-sitl)

The planner can produce successors with its own `allow_handoff` option. It
keeps the active candidate immutable and refreshes the matching planner
status. It stages a successor from the terminal stationary setpoint only
after matching permission, fresh Offboard telemetry and acceptable measured
position, heading and speed. It reports the successor ID after the guard
grants that candidate a lease. An expired goal, incompatible approach or
map revision change withdraws the plan.

The isolated planner-follow fixture provides the track and corridor. The
planner generates all flight candidates, including the stationary entry and
handoff windows. The test uses short legs and longer map and candidate ages
for the synthetic corridor under slower wall-clock simulation. The
revalidation fixture changes occupied cells outside and inside the executing
flight envelope. It verifies renewal for the same trajectory identity and
Hold after obstruction. Live depth mapping and a map update during a pending
handoff remain separate integration cases.
[Planner follow fixture](../../simulation/README.md#verify-planner-generated-follow-legs)

The SITL timing results measure the DDS output observed by the test
process under the ordinary headless forest workload. Hard deadlines
require end-to-end testing on the target companion computer under its
actual workload and scheduling configuration.
[Timing results](../development-environment.md#offboard-adapter-timing)

- [PX4 Offboard mode and heartbeat](https://docs.px4.io/v1.18/en/flight_modes/offboard)
- [PX4 ROS 2 clocks and command service](https://docs.px4.io/v1.18/en/ros2/user_guide)
- [PX4 DDS topic definitions](https://docs.px4.io/v1.18/en/middleware/dds_topics)
