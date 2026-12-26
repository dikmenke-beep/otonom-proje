# Phase 4C feasibility gate

Run from the workspace root after sourcing Jazzy.

```sh
python3 -B dynamic_demo/phase4c/timing.py dynamic_demo/phase4c_evidence/timing.json
python3 -B dynamic_demo/phase4c/replay_audit.py dynamic_demo/phase4c_evidence/replay-audit.json
sha256sum -c phase15j/project.sha256
```

The timing forecast samples possible start times at 50 ms and measured
cylinder positions at up to 20 ms. It uses the actual nominal odometry
trajectory and re-times that same spatial trajectory for the 0.8x and 1.2x
scenarios, capped at 0.10 m/s. It assumes the robot continues on that trace
until the obstacle settles. A moving robot may react to the obstacle, but
this screen does not credit unmeasured braking or replanning.

The analysis transforms map plans into odometry coordinates with the last
map-to-odom TF observed by plan receipt, then anchors odometry at the
known Gazebo spawn. This gives an estimate for offline comparison. Moving
robot testing requires a separately verified, time-aligned world frame.

No trigger commands are produced. The feasibility gate blocks operational
implementation and isolated actuation until the scheduling conflict has
a reviewed resolution. Phase 4B has explicit start/return requests and a
physical failure latch. It has no supervisor-controlled stop or resume
command. That extension needs its own validation before moving-robot use.

A future testable state machine would gate each goal by accepted action
identity, matching successful predecessor result, relevant fresh plan,
fresh common-frame pose and swept clearance. Proposed states are WAITING,
DEFERRED, OUTBOUND, HELD, RETURNING, COMPLETE, and FAILURE. Column 4 consumes
an explicit successful G5 result before considering RETURNING. Column 7
requires column 4 COMPLETE at measured home. A deferred or missed window is
recorded explicitly. An invalid safety input during motion calls for a
validated safe-stop path. A physical FAILURE remains latched.

The offline screening radius is 0.50 m center-to-center. Its provisional
budget includes 0.25 m for the Collision Monitor stop zone, 0.15 m for the
obstacle, 0.05 m for pose/frame uncertainty, 0.018 m for 0.10 s at combined
maximum speed, 0.016 m for the obstacle braking distance at 0.20 m/s²,
0.010 m for the robot stopping distance at the configured 0.50 m/s²,
and 0.006 m for sampling and rounding. These are design assumptions for
screening, not measured closed-loop braking or live acceptance thresholds.
