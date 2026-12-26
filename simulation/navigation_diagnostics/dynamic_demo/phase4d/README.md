# Phase 4D isolated physics and safety tests

Only Phase 4D's generated worlds load this controller. The test observation
flag is enabled only in the robot-free synthetic and contact tests.
Positive Gazebo tests read the stationary Burger's native world pose in
the same update thread and frame as the controlled links. The original
production spawn and world files are untouched. Positive test observation
uses (0.5, 0.55, 0.01) with no drive commands.

The accepted 0.20 m/s² control law, contact latch, effort cut, damping,
2 mm lift, settling and progress/timeout logic come from Phase 4B. Each
column now has a single configured outbound leg. The normal sequence
uses WAITING, MOVING and SUCCESS. A safety intervention uses BRAKING
and HELD. It takes an explicit rearm after 250 ms of uninterrupted
fresh clearance, with one rearm per column. A held column reserves
the single movement slot. Physical FAILURE prevents downstream commands.
Neither SUCCESS nor FAILURE can restart. The controller has no return
or home interlock command.

The safety capsule includes the complete remaining sweep. Reserves use
a 0.50 m floor and the approved 500 ms no-robot-braking budget
(0.602 m at 0.08 m/s and 0.631 m at 0.10 m/s). Native simulation
samples are checked every tick. Samples separated by more than
0.10 simulation seconds, non-finite positions, missing robot poses,
or observed speed beyond the 0.105 m/s measurement tolerance fail closed.
The 0.005 m/s tolerance is bounded within the positional uncertainty
budget over the modeled braking horizon. Native poses require no external
map-to-world transform. An invalid external frame must prevent the
higher-level trigger from dispatching. Test inputs simulate unavailable,
stale, invalid-frame and prohibited-proximity observations. The recorded
latency is from injection at a paused simulation boundary to the first
braking sample after stepping. Host or live-adapter wall latency is a
separate unmeasured quantity.

## Reproducing the isolated evidence

Use a fresh output directory for each invocation.

```sh
dynamic_demo/phase4d/run.sh dynamic_demo/phase4d_evidence/example --mode 4
python3 -B dynamic_demo/phase4d/verify.py dynamic_demo/phase4d_evidence/example 4
python3 -B dynamic_demo/phase4d/verify_policy.py /tmp/phase4d-policy.json
```

Other simulation modes are 7, combined, safety and negative. The verifier
expects negative for the physical-contact case. None uses Nav2, SLAM, or
the mission. The safety test permits a second synthetic fault after one
rearm and confirms that the column thereafter remains held.

## Live integration contract

The pure state policy in live_trigger.py consumes accepted goal identity,
a separately confirmed predecessor result with error code zero, signed
simulation time/paused status, current transformed remaining plan, robot
pose and speed, and controller states. The stage adapter must associate
the plan with the active action using goal identity and target checks.
A bare active-goal file, goal-window end, or unassociated /plan is
insufficient. An adapter must preserve the actual original spawn, retain
the baseline Nav2/SLAM configuration, serialize the request/ack protocol,
and track acknowledged commands without replay. The reference simulation
seconds in the prior study are never dispatch deadlines. The policy has
no automatic rearm and no robot-side command publisher.

The evidence journal records raw /scan, /plan, full costmap and incremental
updates, /tf and /tf_static, /odom and /clock, matching action identity
and result, trigger decisions, native cylinder telemetry and contact logs.
A read-only adapter must archive the raw messages and preserve the source
and receipt stamps. For a candidate replan, save the pre-motion remaining
plan footprint, the first newly observed returns, the associated new
marked cells and a later plan for the same action. Rasterize both paths
in a common timestamped world grid; classify as a candidate only when
newly lethal cells overlap the old remaining footprint and the new one
clears those same cells. Inspect competing causes and periodic replanning
before attribution. Keep simulation obstacle truth in the evidence
directory and the environment process. It is never an input to Nav2.

Pure policy/causal-classifier fixtures are covered. Wiring and validating
the live ROS action/TF/plan/costmap adapter, end-to-end latency, and proving
actual robot reaction are outside the isolated tests.
