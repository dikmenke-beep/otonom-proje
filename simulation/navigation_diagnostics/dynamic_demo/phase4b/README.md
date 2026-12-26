# Phase 4B isolated movement validation

The production obstacle configuration now uses column 3 endpoint (0.91, -2.22).
The archived configuration records the superseded coordinates for provenance.
The test runner reads the approved endpoint from the current configuration.
Its negative case adds one test-only box on the approved path. All test worlds
are generated under their own evidence directories from the Phase 3 world.

The world coordinator owns one prismatic-joint controller per configured
model. Local, sequenced requests are read at simulation update boundaries.
Each controller retains the Phase 4A.1 acceleration, braking, settling,
progress watchdog, timeout, contact latch, and zero-effort failure command.
It changes the sign of the axis command for the explicit column 4 return.
The column 4 lower joint limit sits 20 mm below home along the axis, leaving
its commanded home inside the joint range just as for the outbound endpoint.
Only one controller can move at a time. Any failure blocks further commands
for the entire isolated simulation. In the combined world, column 7 is
eligible only after column 4 has successfully returned and is physically at
home. In an independent column 7 run, column 4 is static and the harness
checks its recorded home position before issuing a command.

The observer uses the installed Burger at (0.5, 0.55, 0.01) with zero yaw.
The runner sends no drive commands. The production launch and its spawn
pose are separate. The negative test runs without a robot.

From the workspace root, source Jazzy before regenerating reference plans.
Build and launch each case with a new evidence directory.

```sh
source /opt/ros/jazzy/setup.bash
python3 -B dynamic_demo/phase4b/paths.py dynamic_demo/phase4b_evidence/recorded_paths.json
dynamic_demo/phase4b/run.sh dynamic_demo/phase4b_evidence/example-4 --mode 4
python3 -B dynamic_demo/phase4b/verify.py dynamic_demo/phase4b_evidence/example-4 4
```

Run three independent cases in mode `4` before three cases in mode `7`.
Use mode `combined` only after the independent cases pass. Mode `negative`
exercises the return interlock, a physical obstruction, and the failure latch.
The geometry recheck consumes successful combined-run summaries.

```sh
python3 -B dynamic_demo/phase4b/clearances.py dynamic_demo/phase4b_evidence/combined-1
```
