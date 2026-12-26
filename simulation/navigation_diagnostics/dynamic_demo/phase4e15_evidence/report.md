# Phase 4E.15 dynamic trigger replay

**Dynamic readiness failed under the unchanged active-motion policy.**
No live simulation, navigation mission or GUI was launched. The
controller and prior implementations were left untouched.

## Transform diagnosis

The exact decision at 46.040 simulation seconds concerned a newly
received global plan stamped 46.048 s in map. The coherent TF buffer
contained map-to-odom through 46.000 s. The same source-time transform
lookup used by the unchanged adapter raised future extrapolation of
48 ms when converting that new plan into the frozen world registration.
This is a lack of TF coverage of the requested plan stamp, rather than
a missing frame graph or an invalid measurement of the physical
cylinder. The archived new plan arrived 3.009 ms before that decision.
The old validated plan stamp was 45.069 s, already 971 ms behind the
46.040 s clock. It could not substitute within the existing 500 ms
plan-age gate. Association recovered at 46.064 s. The replay recovered
the same exact-time extrapolation failure at six logged plan rejections.

## Complete archived interval and earliest crossing

The replay indexed 26,342 G1/G2 frame evaluations. G1 is not an
obstacle trigger stage. It fed recorded TF, odometry, plans,
action events and status in callback order into the accepted matching,
trigger and active-motion functions. Recorded same-tick native physics
poses and the frozen registration were used. No subsequent goal or plan
was invented. The 424 trigger-eligible G2 frames were between 45.074
and 45.569 sim s. These are possible dispatch instants under the
unchanged trigger checks, not native command acknowledgements.

The first unchanged active-motion guard rejection for the earliest
hypothetical dispatch was stale_plan at 45.573 s, only 0.499 sim s
later. All eligible instants precede that stall. This precedes the
well-known 46.040 transform loss. The first two archived applicable
plan stamps differ by 979 ms. A candidate bounded cache of same-goal
transformed plans, preserving the original stamp and 500 ms cap,
produced the same first brake. No runtime cache or policy change was
implemented. A later independent common-frame failure occurred at
47.825 s, with insufficient same-time odom TF coverage.

The previously measured approved obstacle profile lasts 14.745 sim s,
so the earliest hypothetical completion including settling is 59.819 s.
Archived G2 ends at 58.374 s. Removed obstacles and a missing G3 trace
make a full successful crossing and G2/G3 handoff impossible to
certify from this replay; the earlier brake already rules out any
eligible start in the archived G2 trace. Minimum distance from the
archived post-trigger robot center to the entire approved swept
centerline was 0.996 m through the recorded end of G2. This is not
a measured live moving-cylinder clearance. Physical conditions at
start and plan continuity through movement are separate dependencies.

## Alternatives for approval

1. Preserve current active-motion semantics and have the actual
   planner produce associated plans whose exact transform is usable
   within every 500 ms window, while preserving coherent native/ROS
   observations and the approved G2/G3 handoff. Replay and a focused
   live check would need to demonstrate the full crossing-length
   window. This may require approval for planner scheduling changes.
2. Explicitly revise the active-motion plan dependency. Retain fresh,
   goal-associated plan relevance at dispatch. Consider whether only
   plan refresh gaps can be tolerated during an already authorized,
   natively supervised motion. Preserve independent braking for
   physical or required safety observation loss and fail the causal
   evidence claim when plan/TF evidence is incomplete. This changes
   approved braking semantics and was not implemented.

No republishing with fresh timestamps, transform extrapolation,
freshness extension, geometry change or forced trigger was used.

## Results

| Category | Status |
|---|---|
| Callback-order diagnostic replay and exact transform cause | PASS |
| Eligible archived start instant | PASS, counterfactual only |
| Sustained dynamic trigger readiness | FAIL |
| Complete mission and actual obstacle outcomes for columns 3, 4 and 7 | UNVERIFIED |
| Causal replanning for columns 4 and 7 | UNVERIFIED |
| Live physical safety and resources in Phase 4E.15 | UNVERIFIED, no run |
| Protected integrity and no live process launch | PASS |

Four vCPUs and about 3.9 GiB of free disk were checked. All six
baseline files and accepted native controller checksum manifests
passed. The protected Phase 4E.11 controller was not rebuilt.

The Phase 4E.14 stationary run passed its functional gate but its
adapter exited 1 at teardown. rclpy failed to convert a Python
subscription message in take_message with a PyBind argument
conversion RuntimeError. All groups nevertheless terminated and
Collision Monitor exited normally. The Phase 4E.14 G1/G2 processes
exited zero. This remains a recorded shutdown error rather than a
clean stationary adapter exit.
