# Phase 4E.7 safety architecture review

## Confirmed timing failure

At the last rejected check, ROS simulation time was 7.857 s. The latest
causal native pose was 7.857 s and the odometry message was 7.860 s.
The inserted odom-to-base TF was only 7.780 s and map-to-odom TF was
7.800 s. The selected common time was consequently 7.780 s, within the
100 ms simulation-age limit. There was a native sample or valid
interpolation bracket for that time. The code returns
`stale_native_bracket` only after finding that bracket, then rejecting
an endpoint under the existing 400 ms wall receipt-age rule. A missing
or too-wide history bracket has its own earlier rejection. Exact receipt
times of the rejected endpoints were not recorded. The last good
bracket was 7.698–7.703 s with a 5 ms source spacing and endpoint
receipt ages of 392.74 and 366.96 ms at validation.

The 128-entry bounded rings were sufficient to retain the needed
samples in the failure. More retention would preserve stale endpoints
without making them usable. The adapter constrained both endpoints
to the causal ROS clock, refused extrapolation and limited the
interpolation gap to 50 ms. Exchanging callback receipt time for a
fresh interpolation timestamp would bypass the wall-age guard.

An exact-stamp join recovered 18 odom/TF pairs near termination. At
7.780 s, the TF callback ran 388.08 ms after the matching odometry
callback. The TF DDS source timestamp followed its odometry peer by
0.474 ms, and DDS receipt by 0.407 ms. Across the joined interval, the
TF callback lag reached 393.04 ms relative to odometry while the
absolute DDS receipt difference was at most 2.92 ms. In the final
sequence the TF source timestamps advanced on 20 ms simulation
increments. This localizes the dominant relative delay after middleware
receipt and before adapter callback entry, rather than inside the
measured 2.99 ms TF insertion operation or at publication of those
odometry transforms. Executing one callback per spin while handling
multiplexed TF, frame checks and controller file reads is consistent
with a subscription backlog. The archive cannot identify exact
executor scheduling, queue occupancy or host descheduling. Real-time
factor of 0.250 made a 77 ms simulation lag more consequential in wall
time. A new heartbeat and fresh clock could not restore the common
observation. The supervisor stopped at 619.71 ms.

## Observation dependencies and failure behavior

| Consumer | Observation | Existing requirement | Failure consequence and justification |
|---|---|---|---|
| Native physical controller | Robot/cylinder world poses, simulation step and native robot movement | Current physics update. Positive finite time delta and at most 100 ms simulation time between robot samples. | Invalid input inhibits motion or starts braking. Swept-volume clearance is computed in the native world frame with the approved reserves. |
| Native physical controller | Adapter lease, clear state, explicit rearm, contacts | Lease at most 200 ms old on both monotonic wall and simulation clocks, with existing 15 ms simulation lead allowance. A start or explicit rearm requires 250 ms of simulated clear conditions. Contact and failure are latched. | Expired lease rejects new starts/rearms and independently brakes active motion. A latched failure rejects further commands. No implicit rearm. |
| Robot navigation and mission supervisor | Advancing ROS clock, scan, odom, Nav2/Collision Monitor health, process health | Existing stack and mission watchdogs apply. The adapter heartbeat watchdog checks 1 s heartbeat/clock receipt and 2.5 s scan receipt in wall time. The mission client separately watches its advancing clock and scan/odom. | Genuine navigation or process-health fault keeps its existing abort or robot stop handling. Collision Monitor uses scan in the robot's own frames and configured stop zone. |
| Environment trigger | Accepted action UUID, predecessor success result, mission stage | Exact active UUID and stage; accepted predecessor status; a plan no older than 500 ms sim and within the existing per-stage first-plan window. | Inhibit trigger on mismatch, absent plan, unverified route interaction, or unknown obstacle state. Goal identity alone does not certify a geometric interaction. |
| Environment trigger and lease producer | Latest native data, same-time odom/TF match, controller state and costmaps | Latest native receipts within 400 ms wall; clock receipt within 250 ms wall; common timestamp and controller source age within 100 ms sim. Native bracket within 50 ms sim and both receipts within 400 ms wall. Frozen registration and 25 mm / 0.035 rad tolerances. Existing scan/costmap age checks apply. | Currently blocks triggers/lease and feeds the universal 500 ms wall abort. Cross-frame match is essential for reliable plan interaction but does not directly determine the native swept-volume reserve. |
| Causal evidence | Time-aligned scan, obstacle trajectory, new costmap obstruction, same-goal replacement plan and robot route | Source-time association and bounded spatial uncertainty appropriate to the claimed obstruction. Prior 55 mm bound at 3.5 m is insufficient by itself. | Withhold attribution or mark the experiment unverified if any necessary evidence is missing. Evidence must never refresh a safety observation or feed navigation. |

Collision Monitor observes obstacles through LiDAR. It cannot substitute
for native actuator braking, lease fencing, the contact latch or fresh
confirmation that the columns are stopped. A fresh adapter heartbeat
does not prove any of these.

## Smallest defensible change, pending approval

Keep the native controller, all time/position limits and independent
watchdogs. In the supervisor only, distinguish an experimental
cross-frame outage from loss of physical or navigation health:

1. Immediately inhibit obstacle requests and stop renewing the lease on
   any invalid required trigger observation. Preserve the original
   source timestamps and 500 ms outage accounting.
2. If the only outage is the historical ROS/native match or causal
   evidence, allow the robot mission to continue past 500 ms **only**
   with independently fresh native proof of stationary obstacles
   (WAITING, SUCCESS, or a confirmed HELD), no pending or in-flight
   command, a revoked/expired lease or an equivalent independently
   verified command fence, and every navigation and physical-health
   watchdog healthy. Demonstrate those conditions before enabling
   the behavior. If an already-started movement or pending command
   was present when the outage began, keep the original abort rule
   for that episode. Brake an active movement immediately under the
   existing policy and independent lease. Unknown native state is
   treated as unsafe, never as stopped.
3. Keep the critical abort path for contact, native/controller failure,
   lost native safety state, navigation-health faults, or inability to
   confirm command fencing/stationary state. Do not use completion of
   unaffected robot navigation to mark a missed trigger, failed
   crossing or missing causal proof as success. A held obstacle cannot
   restart automatically, and restored evidence cannot reopen an
   expired first-plan trigger window.

This changes the current automatic mission-abort behavior for a verified
stationary case. It requires explicit approval before implementation.
There is no proposed change to the uncertainty budget, acceleration,
speed, clearance, controller binaries, robot frames or source age
limits. The residual risk is incorrect stationary/fence classification,
a missed obstacle demonstration, or continuing a robot mission whose
geometry claim cannot be validated. Require independent fresh native
state and existing contact/navigation supervision; fail closed if two
checks disagree. A scheduler-only improvement that services timely TF
could retain the original abort rule. Exact remediation of scheduler
delay was not established by this archive. Larger history, an older
TF sample, extrapolation or a looser receipt limit cannot solve this
specific failure without violating current semantics.

## Gate results

| Category | Status |
|---|---|
| Recorded bracket rejection reproduced and localized | PASS |
| Retention, delayed TF/native poses, missing and stale data, no extrapolation and heartbeat/outage fixtures | PASS |
| Existing independent braking and expired lease rejection | PASS, reused accepted Phase 4E.2 fault evidence |
| Exact executor/host scheduling mechanism | UNVERIFIED |
| Phase 4E.6 runtime freshness gate | FAIL |
| Phase 4E.7 stationary runtime or G1/G2 validation | UNVERIFIED, no simulation launched |
| Proposed mission-abort separation | UNVERIFIED, approval required before implementation |
| Baseline and accepted controller integrity | PASS before and after |

The replay evidence is bounded to the terminal window and uses the
existing losslessly archived physics evidence without copying or
rewriting it. The simulator, ROS stack, GUI and full mission were not
started.
