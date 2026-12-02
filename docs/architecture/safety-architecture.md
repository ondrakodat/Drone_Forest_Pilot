# Safety architecture

The safety supervisor evaluates navigation permission independently of
exploration, planning and visualization. The vehicle adapter enforces that
permission and monitors its own link. The flight controller retains final
authority over mode transitions and failsafes.

## Admission and revocation

1. Start with navigation inhibited. Require fresh and valid mandatory sensors,
   localization, map, trajectory and vehicle state, with known connection and
   time synchronization.
2. Verify that trajectory samples have ordered timestamps, valid frames and
   finite states. Check vehicle motion limits and the swept volume, including
   vehicle dimensions, localization uncertainty and stopping clearance.
3. Treat occupied, unknown and out-of-bounds regions as disallowed for ordinary
   navigation. Require known free space for both the candidate and the
   stopping envelope.
4. Bind permission to a trajectory identity, map revision and bounded lifetime.
   The adapter rejects stale or unmatched requests and stops sending
   authorized motion when permission is withdrawn or expires. Reassess
   permission when the map or any required input changes. Failure to deliver
   a revocation still causes permission to expire at the adapter.
5. On fault, request the response configured for the current vehicle state
   and control mode. Validate the response through observed mode or
   acknowledgement and surface failure to confirm it. If communication is
   lost, the flight controller's configured failsafe determines the outcome.

## Supervisor states

| State | Navigation permission | Entry condition |
| --- | --- | --- |
| `NORMAL` | Available after candidate validation. | Mandatory inputs are healthy and recovery is complete. |
| `DEGRADED` | Inhibited. | A required input is unavailable or degraded before motion. |
| `STOP_REQUESTED` | Revoked. | Offboard motion loses authorization or Offboard is detected before recovery. |
| `EMERGENCY` | Revoked. | A severe condition or failed normal response requires emergency handling. |
| `RECOVERY_PENDING` | Inhibited. | The immediate fault has cleared and state must be revalidated. |

A new fault during recovery returns the supervisor to the state appropriate
to its severity. Recovery requires a continuous healthy dwell, confirmed
vehicle state and current independent clearance. An emergency latches until
an operator calls `safety/reset_emergency` after the vehicle exits Offboard
and clears the severe fault.

The default core publishes raw input health. Forest bringup additionally
publishes `safety/navigation_permission` and `safety/safe_response`, with
combined faults on `safety/status` and changes on `safety/events`. Both
lease expiry and a local receipt watchdog are required at the consumer.
The independent `safety/check_clearance` service validates the padded
sweep against its own latest fresh occupancy snapshot. The opt-in SITL adapter
connects the safety outputs to autopilot mode requests and acknowledges them
separately from observed confirmation.
[Supervision decision](../decisions/ADR-008-navigation-supervision.md) ·
[Clearance decision](../decisions/ADR-005-swept-voxel-clearance.md) ·
[SITL Offboard decision](../decisions/ADR-009-sitl-offboard.md)
