# Phase 4E.16 plan-only coordination gate

**Stopped before a runtime policy change or live test.** A plan-only
exception would avoid the first plan-age/transform failures in the
archive only if independent moving-state safety were already proven.
The same trace then loses the existing required common frame during the
crossing. Under the approved narrow scope that loss must still brake.

## Independence audit

The frozen Phase 4E.11 controller does independently read the Gazebo
robot and column poses in physics, derive native robot speed from
consecutive updates, verify measured joint speeds and observation
health, and evaluate the remaining capsule against the complete
0.602/0.631 m reserves and 0.50 m floor. It gates commands by the native
lease and epoch, and transitions a moving column to braking on a fault,
clearance violation or lease loss. Native contact/failure latching and
explicit rearm are separate from global plans. Phase 4E.11 isolated
physics remains accepted evidence for those native checks, including
0.400 sim s and 15.96 mm measured braking.

The native status reports post-update sequence/time, lease and epoch,
per-column measured velocity and state, health, pending/in-flight and
latched failure. It does not publish an atomically associated numerical
swept clearance or native robot velocity; the safety CSV is
transition-only. This is not a defect in native enforcement. It matters
when interpreting a status-only Python replay. Phase 4E.14's connected
Python diagnostic accepts only acknowledged fenced stationary status
with no commands, has no authorized moving epoch or scoped plan-gap
renewal in its live path, and still requires fresh matched common
observations. Its native state cannot establish the composite live
conditions for an already authorized moving column. The existing native
watchdog also does not validate ROS goal identity, Collision Monitor
health or the bounded planned goal handoff; those remain independent
dependencies. No missing safety input was filled from a file's last
observed value.

## Replay gate

The Phase 4E.15 replay identified an eligible initial dispatch at
45.074 sim s. The existing guard first brakes at 45.573 s on a stale
plan. At 46.040 s a new plan needs TF beyond available coverage.
Those observations are plan-only failures and do not prove a physical
fault. They also cannot authorize a new dispatch or rearm.

Even if only those two categories are exempted, at 47.825 s the
recorded common-frame observation fails with no_fresh_common_tf_stamp.
There, the newest inserted odom TF is 47.720 s, over 100 ms behind the
clock. This is a failure of frame_snapshot itself, not of transforming
a new plan in snapshot. It occurs 2.751 sim s into the hypothetical
crossing, before the 14.745 sim s validated profile can finish. It is
not evidence that native Gazebo poses failed. With the current policy
it does mean the required common observation is unavailable, and
the active-motion guard requests braking. This phase's approval
explicitly excludes treating that loss as a plan-only gap. The archive
contains 1,078 invalid frames in 10,569 evaluated frames from the
earliest hypothetical trigger through G2. It contains no moving
obstacle or G3 handoff, and ends at 58.374 s before the earliest
hypothetical settling at 59.819 s.

Eleven offline checks passed for the unchanged mechanisms, including
fresh plan dispatch, stale-plan refusal, held/no automatic rearm,
conflicting motion interlock, required common-frame brake, active
outage latch through later hold, health/failure/nav fail-closed and
reused native lease-expiry brake. These are not live tests of a new
plan-only policy. No runtime exception or new protocol was added.

The next dependency is evidence of a coherent, independently healthy
active-motion interval through the required crossing and goal handoff.
The existing archived trace does not establish that interval. Restoring
the required common-frame stream without relaxing its thresholds fits
the current scope; allowing motion despite a general common-frame
outage would require separate approval and was not attempted.

| Acceptance category | Result |
|---|---|
| Frozen native independence audit and unchanged safety checks | PASS |
| Independent native expiry, braking and rearm evidence | PASS, accepted Phase 4E.11 evidence |
| Dynamic readiness under narrow plan-only exception | FAIL |
| Corrected runtime policy and focused live validation | UNVERIFIED, gated off |
| Complete mission, each moving obstacle, and causal replanning | UNVERIFIED |
| New live physical safety and resource results | UNVERIFIED, no live run |
| Project integrity and process state | PASS |

Four vCPUs and 3.9 GiB free space were observed. The six baseline files
and accepted native binaries matched before and after the offline audit.
No simulator or GUI was launched. The copy-free JSON report reuses
the previous checksum-verified compressed logs.
