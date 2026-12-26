# Phase 4E.2 first live run

Overall result **FAIL**. One autonomous mission was started. The supervisor
terminated it during G3. There was no retry.

## Safety gate

Suspending the adapter at cruise speed left Gazebo running. Its independent
lease watchdog entered braking within 0.116 simulation seconds of suspension
and reached HELD after another 0.400 simulation seconds and 0.015960 m.
Gazebo rejected a new outbound request while the lease was stale. There were
no unintended contacts or navigation actions. The native 0.602 m and 0.631 m
envelopes and the 0.20 m/s² brake law were preserved. The fault fixture
physically exercised the 0.08 m/s profile; the 0.10 m/s stopping measurements
remain those from Phase 4D.

## Live results

| Goal | Accepted (sim s) | Result (sim s) | Outcome |
|---|---:|---:|---|
| G1 | 21.320 | 39.003 | SUCCEEDED, code 0 |
| G2 | 39.006 | 52.250 | SUCCEEDED, code 0 |
| G3 | 52.254 | 57.352 | Interrupted by supervisor; no terminal Nav2 status or code |
| G4 | | | Not sent |
| G5 | | | Not sent |
| G6 | | | Not sent |
| G7 | | | Not sent |
| START | | | Not sent |

Action UUIDs are in `mission-events.jsonl`. The robot traveled 3.106 m over
the recorded action window of 36.032 simulation seconds, which ended at the
interruption. The first accepted action to final heartbeat interval was
93.530 wall seconds.

Column 3 was commanded at 39.032 simulation seconds after the 39.008 G2
plan, with confirmed G1 success. Gazebo acknowledged and began the
outbound command at 39.033. The adapter requested braking at 39.135 for
`stale_or_invalid_pose`; Gazebo entered BRAKING at 39.143 and HELD at
39.254. The latest received odometry had speed 0.1000000000000223 m/s,
which fails the adapter's strict floating-point comparison with 0.10.
Actuation lasted 0.110 simulation seconds before braking, and the braking
interval was 0.111 simulation seconds. The cylinder moved 2.420 mm;
endpoint error was 1.13358 m. Minimum center separation during movement
was 2.297 m. Minimum throughout the run was 1.009 m, equivalent to
0.709 m nominal surface clearance using two 0.15 m radii. No rearm was
issued. The same-goal plan at 39.336 is archived, but there was no evidence
of a new path obstruction or obstacle-driven replanning.

Columns 4 and 7 remained at their original positions with no command.
Their stages were never reached. Minimum run-wide center separations
were 2.516 m and 1.826 m respectively (2.216 m and 1.526 m nominal
surface clearance). The actual final 7–8 surface gap was 0.800 m.
There were nine collision cylinders, nine visual cylinders, and zero
unintended recorded contacts.

## Abort diagnosis and cleanup

The supervisor raised `Required common-frame context unavailable for over
500 ms`. Around the abort the adapter reported missing time-aligned TF and
intermittent stale controller state. The last valid common-frame snapshot
at 57.155 simulation seconds was only 0.230 wall seconds before the final
invalid heartbeat at 57.249. The watchdog only updates its last-valid
timestamp when a 250 ms periodic heartbeat happens to report a valid
snapshot; the evidence therefore does not establish a continuous 500 ms
loss. The exact transform lookup causing each rejection was not logged.
The gate needs to use an explicitly published last-valid context timestamp
and record the freshness failure details before another live attempt.

All owned process groups were empty after cleanup. Collision Monitor
reported exit code -11 during its teardown after deactivation and a TF
extrapolation message. This was after the abort, so it was not the trigger
for termination. Orderly Collision Monitor shutdown was not verified.

The four-vCPU VM averaged 84.3% CPU (93.8% peak sampled); peak summed
stack RSS was 1.35 GiB, minimum available memory 5.64 GiB, and last
sampled free disk 3.72 GiB. The real-time factor was 0.413. The 284 scans
had maximum gaps of 0.200 simulation seconds and 0.848 wall seconds.
All six protected baseline files and both accepted controller libraries
matched their checksums before and after the run.

## Acceptance

| Criterion | Result |
|---|---|
| All eight navigation targets completed | FAIL |
| All three obstacle movements completed | FAIL |
| Column 4 parked at its endpoint and remained there | FAIL |
| Column 7 closed the 7–8 passage | FAIL |
| No unintended contacts during the executed portion | PASS |
| Robot avoided the parked obstacles | UNVERIFIED |
| At least one genuine obstacle-driven global replan | UNVERIFIED |
| Intended column 4 interaction | UNVERIFIED |
| Intended column 7 interaction | UNVERIFIED |
| Successful return to START | FAIL |
| Protected files unchanged | PASS |
