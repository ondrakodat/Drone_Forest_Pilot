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

## Proposed states

| State | Navigation permission | Entry condition |
| --- | --- | --- |
| `NORMAL` | Available after candidate validation. | Mandatory inputs are healthy and recovery is complete. |
| `DEGRADED` | Inhibited. | A required input is unavailable or degraded before motion. |
| `STOP_REQUESTED` | Revoked. | The active motion loses authorization and a normal safe response is requested. |
| `EMERGENCY` | Revoked. | A severe condition or failed normal response requires emergency handling. |
| `RECOVERY_PENDING` | Inhibited. | The immediate fault has cleared and state must be revalidated. |

A new fault during recovery returns the supervisor to the state appropriate
to its severity. Recovery requires fresh inputs, confirmed vehicle state and
a newly validated trajectory. A latched emergency also requires the defined
reset procedure. All thresholds and response modes must be verified in
simulation before they're used to authorize motion.

The supervisor publishes `SafetyStatus` and transition events for
configured input health. The separate permission predicate checks status
freshness, candidate expiry and agreement between the clearance result,
candidate and current map revision. The independent `safety/check_clearance`
service validates the entire padded sweep over straight segments using the
latest fresh occupancy revision. The service publishes diagnostics and the
geometric result. [Clearance design](../decisions/ADR-005-swept-voxel-clearance.md)
