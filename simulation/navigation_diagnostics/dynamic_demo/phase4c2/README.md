# Phase 4C.2 offline optimization

Source Jazzy from the workspace root and run:

```sh
python3 -B dynamic_demo/phase4c2/optimize.py dynamic_demo/phase4c2_evidence
python3 -B dynamic_demo/phase4c2/bridge.py dynamic_demo/phase4c2_evidence
python3 -B dynamic_demo/phase4c2/fine.py dynamic_demo/phase4c2_evidence/fine-grid.json
python3 -B dynamic_demo/phase4c2/refine.py dynamic_demo/phase4c2_evidence
```

The 0.08 m/s reference uses measured Phase 4B positions and settling times.
Alternative profiles integrate the controller's velocity law at 1 ms,
including the 0.2 m/s² acceleration limit, braking toward the endpoint,
and the 150 ms settling gate. They are ideal tracking predictions.
The approved prismatic test joint has a 0.10 m/s velocity limit, so higher
modeled speeds would also require a separately approved test limit change.

The main search evaluates 21 speeds, uses a 100 ms dispatch grid and
samples motion at 50 ms. The nominal interlock refinement uses 5 mm/s
speed increments and a 20 ms dispatch grid. The closest sampled schedules
are also checked at 1 ms for minimum separation. Replay uses archived
odometry anchored at the spawn and a plan transform available at the
recorded receipt. Plan availability includes a 100 ms allowance. A separate
dense check compares the sustained obstruction to successive baseline plans.

The stop envelope retains the 0.50 m floor. It charges the 0.25 m robot
monitor zone, 0.15 m obstacle radius, 0.05 m frame uncertainty, 0.006 m
sampling allowance, both participants' travel during the assessed latency,
obstacle braking travel, and robot travel at 0.10 m/s through the entire
obstacle braking interval. The stopping-latency stress uses the command
delay with a minimum of 100 ms. The dense recheck adds any additional
half-sample travel allowance needed at higher relative speeds.
No assumption of a future replan, Collision Monitor action, or robot
braking is needed to pass this envelope.

Each action is checked before pairing. Column 7 must begin at least one
50 ms evidence sample after modeled column 4 settling at home under every
tested combination of independent delays at a common robot timing rate.
A future live gate would also require measured home position. The optimistic
0.50 m diagnostic intentionally omits the speed-dependent reserve and some
observation criteria. Its pair counts are upper bounds, not eligible schedules.

Projected geometric LiDAR visibility and a scan/map/plan opportunity are
screening proxies. Later unreactive robot proximity to settled obstacles is
reported separately. This analysis has no runtime control interface.
