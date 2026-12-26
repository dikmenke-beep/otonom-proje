# Phase 4C.1 offline timing analysis

From the workspace root with Jazzy sourced:

```sh
python3 -B dynamic_demo/phase4c1/search.py dynamic_demo/phase4c1_evidence
python3 -B dynamic_demo/phase4c1/representatives.py dynamic_demo/phase4c1_evidence
python3 -B dynamic_demo/phase4c1/active_path.py dynamic_demo/phase4c1_evidence
```

The schedule search samples requests and measured Phase 4B motion at 50 ms.
It re-times the baseline robot path at 0.8x and 1.2x with a 0.10 m/s
cap and retains the exact nominal odometry clock for the nominal case.
The result is a grid screen rather than a continuous-time safety proof.
Latency cases are 0, 100, 250 and 500 ms. Independent return and column 7
latencies are paired with a common robot timing scenario. The pair check
requires return settling followed by one extra evidence sample.

The obstacle-center distance to the recorded remaining plan is screened
at both 0.15 m for disk overlap and 0.30 m for combined physical footprint
obstruction. The observer test uses projected mesh and cylinder occlusion
and the configured marking range. It does not model GPU sensor response.
The candidate must retain the remaining-path obstruction and the 0.50 m
center separation for a 1.70 s opportunity consisting of one LiDAR scan,
one global-costmap update and one behavior-tree planning period. That
interval is an opportunity test. It does not guarantee marking or replanning.
For held obstacles, the representative traces also report the unreactive
robot's closest later approach. No collision stop or replan is assumed.

Plan frames are converted using the captured map-to-odom transform available
by receipt, with odometry anchored at the baseline Gazebo spawn.
The first-plan search approximates receipt time from the stage and plan
stamp. The active-plan column 4 analysis adds a separate 100 ms receipt
allowance and only uses each transformed baseline replan after that allowance.
