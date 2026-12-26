# Phase 4E.17 dependency review

**Decision.** The frozen controller can independently enforce native
physical clearance and braking during an authorized movement. An
experiment-side transform is required to associate the original plan
with the planned crossing, but it is not used in the native clearance
calculation. Separating this transform from active-motion lease renewal
and braking would change approved behavior. This review makes no change.

## What actually uses the transform

The Phase 4E.14 adapter uses one common-frame snapshot for several
jobs. It verifies the frozen odom/world registration against native
Gazebo pose at a common timestamp and checks fresh native data, odom
speed, scans, costmaps and column tracking. It then projects the global
plan and goal into the registered world frame and trims the plan at the
robot. If the common snapshot fails, the existing active guard receives
no usable plan snapshot and calls the brake path. The legacy adapter
also uses the common snapshot to allow lease updates. The supervisor
uses that context age for the 500 ms outage rule. This coupling supplies
a check on cross-frame consistency and stale shared inputs. Simply
ignoring the failure would discard valid safety checks along with the
experiment-specific transform.

The frozen Phase 4E.11 controller instead uses the live Gazebo entity
tree. On each advancing physics update it checks native pose, native
robot movement and column measurements, boot and epoch lease validity
and the remaining swept reserve. It brakes on unsafe or missing
inputs and latches contacts and physical failures. Its native unexpected
motion guard uses 0.105 m/s. That guard does not replace the adapter's
existing 0.10 m/s robot speed check and numerical tolerance. Native
status reports measured motion and health with sequence/time, but
does not carry a numerical per-tick clearance or a robot speed field.
The separate log is evidence when a condition changes, not a safety
heartbeat. Neither feature requires ROS map-to-world registration
for native obstacle braking.

| Required observation | Consumer | Safety purpose | Existing independent protection | Consequence of loss | Dependency |
|---|---|---|---|---|---|
| Gazebo robot and column poses and valid speeds; remaining swept capsule | Native controller | Prevent motion that would consume the stopping margin | Per-physics-step native checks, 0.50 m floor and 0.602/0.631 m envelopes | Inhibit motion or brake | Essential throughout |
| Fresh native status/lease, boot and epoch, owned outstanding command, and contact/failure state | Native controller and Python coordinator/supervisor | Prevent stale, conflicting, or unobserved actuation | Native lease expiry, epoch checks, explicit rearm, physical failure latch; supervisor contact inspection | No renewal/dispatch and brake; retain active/pending outage abort | Essential throughout |
| Advancing clock, fresh odometry and LiDAR, valid navigation TF for navigation consumers, active SLAM/Nav2/Collision Monitor, accepted robot-speed checks | Nav2, Collision Monitor, mission and safety supervisor | Keep autonomous control within the validated navigation and stopping assumptions | Existing collision stop zone, lifecycle and mission watchdogs, native unexpected-speed trip | Existing stop/brake or abort remains; unknown health fails closed | Essential throughout |
| Actual action UUID/status, predecessor result and bounded goal handoff | Coordinator and active guard | Keep the authorization bound to the intended mission leg | Native interlock prevents conflicting column motion; it has no ROS goal identity | No dispatch or continuation on an unrelated, failed or unknown goal | Essential experiment authorization |
| Fresh associated global plan and exact plan-to-world projection, verified frozen registration | Initial trigger and qualifying handoff | Establish route relevance and compare the obstacle geometry in a common frame | Independent native reserve checks the physics, not route relevance | No dispatch or rearm; no handoff unless its existing criteria pass | Essential at initial dispatch and qualifying handoff |
| Repeated world/odom position comparison and same-time map-to-world projection during the same already-authorized action | Experiment coordinator and evidence analysis | Detect registration error and validate continued geometry claims | Native physics operates in one world frame. Navigation has its own frame and sensor checks. | Current policy brakes and can abort; proposed separation would inhibit new triggers and mark dependent evidence unverified | Redundant for native clearance **only** when each independent safety gate remains positive; currently an approved active gate |
| Scan and costmap changes, prior/replacement plans, trajectory and frame-conversion uncertainty | Causal evidence analysis | Establish that a specific obstacle caused replanning | None can substitute for causal evidence | Withhold that result; preserve independent scan/costmap availability watchdogs | Essential to claim causality; not a physical actuation input |

The observed 105 ms age at 47.825 sim s invalidated the combined
experiment snapshot. It did not establish that native clearance,
Collision Monitor or the robot pose was unsafe. The stationary archive
also cannot establish that every real active-motion predicate would
have passed. The validated native physics, stationary continuation and
G1/G2 results serve different purposes and are reused as such.

## Minimal implementation, pending approval

Keep the same processes, native protocol and timings. The current
Phase 4E.14 launcher is dispatch-disabled. Its dormant request and
lease writers still use an older file format. Connect one writer in
the existing Python adapter to the already validated boot/epoch/ID
mailbox and use its existing coherent acknowledgements and fresh
monotonic stamps. Keep the warm-start, native monitor cadence and the
command-in-flight interlock. No automatic rearm or command replay.

In the active guard distinguish an **experiment-only projection loss**
from stale or unknown physical/navigation/authorization inputs.
Carry the acknowledged command and its action UUID separately from
the plan snapshot. Continue renewing an already authorized movement
during a loss limited to the experiment's world/odom match only while:

- The same command remains positively identified as active, with fresh
  native health and live epoch/lease, no unresolved conflicting request
  and native physical supervision still operating. Keep the strict
  0.10 m/s robot-speed proof, physical observation freshness, navigation
  watchdogs, navigation TF and Collision Monitor valid.
- The associated navigation action remains valid. Preserve the
  existing column 3 G2-success to fresh G3 association handoff and its
  0.30 sim s bound. A new action or unverified handoff cannot inherit
  authority merely because the native movement is healthy.
- No other critical input is missing. Otherwise stop renewal, brake
  via the existing guard and independent lease, and preserve the
  existing active/pending outage latch and abort rule. An active loss
  cannot be relabeled stationary after braking.

The adapter should still reject transforms outside the existing 100 ms
bound, preserve the 500 ms plan-age check at dispatch, and log lost
evidence with its original timestamps. The supervisor would apply the
existing 500 ms active outage rule to the separately verified required
safety/authorization context. The only mission-abort change would be
that a projection-only failure with all the positive checks above
does not start that active safety timer. The stationary outage path
otherwise stays as approved. This is the specific change needing
approval. No changed localization-accuracy budget or unverified
causal claim is implied.

## Minimum live validation after approval

Use one headless run through G3, with only column 3 eligible and the
four-vCPU, nine-cylinder settings unchanged. Keep all commands
autonomous. This includes the authorized G1-to-G2 start and the
bounded G2-to-G3 handoff because the crossing can outlast G2. During
a naturally occurring projection gap, or one narrowly injected only
into the experiment projection after authorization, record whether the
native movement continues with positive health, fresh lease and
clearance evidence. Do not inject a fault into navigation TF. Record
the accepted command, epoch and goal, actual crossing and parking,
minimum separation, native reserve/health, and navigation outcomes.
Confirm fail-closed behavior against a required-input loss in a
focused regression, reusing the accepted independent native physics
brake test. If the moving run does not encounter an eligible gap,
report gap tolerance unverified. End the run if a critical gate fails.

If this succeeds, perform one fresh full mission with all three
trajectories and causal evidence. Require LiDAR, new costmap obstruction
of the old remaining route, a same-goal alternative plan and actual
following evidence before attributing replanning for columns 4 or 7.

## Fallback demonstration

If the three-column sequence remains infeasible, seek approval to
demonstrate one independently authorized dynamic interaction in
the same nine-cylinder world while retaining the original autonomous
mission. Prefer column 4 as a candidate sustained path obstruction
with a same-goal before/after comparison. Keep columns 3 and 7
parked at their starts during that fallback. Retain column 4's
approved speed and endpoint, the original trigger and watchdogs,
and leave it parked at its endpoint after completion. If its actual
plan does not establish a relevant obstruction, record the result
unverified. This is a limited fallback demonstration, with the
three-column experiment still outstanding. It was not executed or
substituted for the approved design.

| Review category | Result |
|---|---|
| Dependency trace and native safety independence | PASS |
| Approval to change active-motion semantics | Pending |
| Live column 3 coordination and three-column mission | UNVERIFIED |
| Protected checksums and no simulation launch | PASS |

Four vCPUs and approximately 3.9 GiB free were observed. All six
baseline checksums and accepted controller-library checksums passed.
No native, Python runtime, or navigation changes were made.
