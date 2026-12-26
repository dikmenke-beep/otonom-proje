# Phase 4C.3 independent three-obstacle redesign

Run from the workspace root with Jazzy sourced:

```sh
python3 -B dynamic_demo/phase4c3/redesign.py dynamic_demo/phase4c3_evidence
python3 -B dynamic_demo/phase4c3/combined.py dynamic_demo/phase4c3_evidence
```

The offline design retains columns 3 and 4's approved axes and endpoints.
Column 4 parks for the remainder of the mission. Column 7 moves south to
(-1.1, 0.55), closing the passage to stationary column 8 at (-1.1, 0).
The proposed schedule has no return command or column 4 home interlock.
It preserves serialization and requires fresh, stage-relevant plans for
columns 4 and 7. No stock or accepted file is edited by the scripts.

The screen uses the Phase 4C.2 stopping budget, nominal/0.8x/1.2x replay
timing, and independent command latencies of 0, 100, 250 and 500 ms.
It uses the measured column 3 profile and models the changed column 4
speed and column 7 trajectory from the accepted controller velocity law.
The geometry check uses the original six transformed wall meshes. The
connectivity test blocks each swept envelope conservatively on a 25 mm
grid using a 0.175 m robot clearance radius. The active-plan check uses the
most recently available transformed baseline plan with a 100 ms allowance.

Plan timing and robot pose originate in the baseline archive, with odometry
anchored to the original spawn for offline comparison. A robot responding
to parked obstacles can reach later stages from different poses and at
different times. All simulation timestamps are replay references. Live
triggering requires a separately verified common frame and a validated
obstacle-side controlled stop. Geometric LiDAR sight and planning
opportunities do not establish actual detection, marking or replanning.
