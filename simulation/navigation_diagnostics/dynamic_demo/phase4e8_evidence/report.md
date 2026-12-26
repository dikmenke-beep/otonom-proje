# Phase 4E.8 interface gate

**Blocked at the native fencing prerequisite.** No conditional
continuation code or runtime changes were made. The existing supervisor
retains its unconditional mission abort for a common-frame outage over
500 ms. No simulator, robot diagnostic, obstacle command, or dynamic
mission was launched.

## Existing interface

The accepted ColumnCoordinator samples lease eligibility, runs native
observation and checks clearance, then independently opens the request
file. A request may still take the dispatch branch based on a previously
sampled valid lease after a supervisor removes the lease file. Actual
acceptance still requires the existing native clear/start checks.
Tracking rows and command acknowledgements are written separately and
contain no atomic fence acknowledgement. A stationary row does not
prove that a request cannot be accepted during that update. Waiting
for wall lease expiry alone does not acknowledge that a new physics
iteration has observed the expiry and drained the prior acceptance
path. Waiting and checking separate logs would also require controlling
all writers and proving the absence of a pending request.

The high-water request number prevents replay once a number was
consumed. It does not bind an as-yet-unseen higher number to a lease
generation. An expired lease rejects outbound/rearm commands when
sampled expired by the controller. A delayed unseen request observed
after renewal can still take the dispatch path if its number is above
the high-water mark. There is no epoch invalidation acknowledgement.

The existing safety log's reason is `adapter_lease_expired` when the
lease is unavailable even if the underlying native pose observation
failed. The native motion protection still works, but that record
cannot independently certify native observation health during a fence.
Tracking rows expose state and motion, not coherent health and request
fencing. Their existing actual velocity field also uses a zero
fallback when Gazebo does not expose joint velocity. These data are
insufficient to meet the required positive proof.

## Offline probe

The probe replays the Phase 4E.6 terminal record. It contains a
619.712 ms common-frame outage, `stale_native_bracket`, and three
`WAITING` states. The record lacks positive fence evidence. The
existing behavior remains abort. The probe models the ordering in
the accepted coordinator to expose the interval between lease read
and request acceptance, a delayed higher ID after renewal and
native-health masking. It confirms that a consumed sequence cannot
be replayed and an expired lease seen by the native poll rejects a
new command. This model is static evidence of the protocol
limitations; it is not a live reproduction or new braking validation.

The accepted Phase 4E.2 independent watchdog test establishes
0.116 simulation seconds or less from adapter suspension to braking,
about 0.400 simulation seconds from braking to hold, and 15.96 mm
stopping distance, together with expired-lease dispatch rejection.
Those results are reused for the unchanged accepted controller.
They do not certify command fencing across revocation and renewal.

## Required next interface capability

A future reviewed native protocol would acknowledge a fence inside
the same Gazebo update authority as command acceptance. Its report
would bind the fence generation, command acknowledgement/high-water
mark, no pending/in-flight actuation, valid measured motion and
native health for all columns to that update. A fence must reject
old-generation commands after renewal. The supervisor must remember
whether any command was pending or active at the start of the
outage and retain the existing abort for that entire episode even if
braking completes. On recovery a new command still requires a fresh
trigger window or an existing explicit safe rearm; no queue replay.
This is an interface requirement for future review, not an implemented
change or request to widen any safety limit.

## Acceptance

| Category | Result |
|---|---|
| Phase 4E.6 outage replay and ordering probe | PASS |
| Race-free native fence and fresh joint proof | FAIL |
| Conditional continuation, operational transitions, recovery and new regression matrix | UNVERIFIED |
| Independent native braking and expired sampled-lease dispatch rejection | PASS, accepted Phase 4E.2 evidence |
| Stationary stress and G1/G2 diagnostics | UNVERIFIED |
| Complete mission, triggers, physical clearance and causal replanning | UNVERIFIED |
| Process cleanup | PASS, no run launched |
| Protected baseline and controller integrity | PASS before and after |

No live CPU, memory, scan, timing or obstacle measurements were
collected. The four-vCPU host and the existing project and safety
limits were preserved. The workspace had approximately 3.7 GiB
available during inspection. The offline evidence is bounded and
no prior evidence was rewritten.
