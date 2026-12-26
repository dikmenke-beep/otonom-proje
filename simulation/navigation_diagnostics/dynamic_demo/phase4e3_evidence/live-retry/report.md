# Phase 4E.3 live retry

Overall result **FAIL**. The focused regression gate passed and one
headless autonomous mission was started. A common-frame freshness
outage stopped it during G1. There was no second attempt.

## Corrections and regression

All 22 assertions in `../regression.json` passed. The shared adapter,
trigger and handoff speed check accepts the recorded
0.1000000000000223 m/s input and rejects real overspeed, negative,
missing, nonnumeric, NaN and infinite readings. The stopping model and
native coordinator binary are unchanged. The prior independent native
heartbeat and braking fault evidence still applies to that binary.

The supervisor uses the last actual valid observation timestamp, in
monotonic wall nanoseconds. A recorded 230 ms interval did not trip the
freshness gate, a 500 ms interval was permitted and a longer one tripped.
Repeated or invalid source observations did not refresh the timestamp.
Missing transforms and controller samples remained fail closed. The
causal controller lookup prevents a physics tick ahead of the ROS clock
from masking an available fresh sample. In the focused Phase 4E.2 TF
replay, all 13 probes found a bounded causal TF lookup with the new
timestamp selection. None succeeded with the old fixed offset in the
same replay. The replay did not reproduce live callback scheduling.

## Runtime outage

The last successful common-frame validation occurred at 21.266
simulation seconds. The supervisor measured 579.636 ms monotonic wall
time since that validation and terminated. It did not infer the interval
from the last heartbeat with a valid flag. The diagnostic identified TF
extrapolation, unavailable bounded transform time, and world/odom
disagreement. The journal received odom-to-base TF at 21.380 while the
separate lookup buffer still ended at 21.280. A post-run reconstruction
also shows that comparing archived TF with later native poses can
create substantial yaw error. Near 21.328 the reconstructed mixed-tick
error was 2.761 degrees, versus 0.013 degrees for a same-tick comparison.
The reconstruction does not identify the exact internal pair used for
each failed check. The blocker is bounded coherent observation delivery
under live motion. It needs a shared TF ingestion boundary and matched
native pose history for the consistency check, with the existing
freshness and safety requirements enforced.

## Mission and obstacles

| Goal | Result |
|---|---|
| G1 | Accepted at 20.411 simulation seconds. Interrupted at 21.587 with no terminal Nav2 status or result code. |
| G2, G3, G4, G5, G6, G7, START | No goal sent. |

The recorded action window was 1.176 simulation seconds. First accepted
action as observed by the adapter to supervisor abort was 3.354 wall
seconds. Native robot travel during the action window was 0.09345 m.
No obstacle command was issued. Columns 3, 4 and 7 all remained at their
initial positions with peak joint speed zero. Minimum measured center
separations for those columns were 3.063, 2.520 and 1.826 m. These
correspond to nominal surface clearances of 2.763, 2.220 and 1.526 m.
The final 7–8 gap was 0.800 m. There was no path-obstruction or
obstacle-driven replan evidence.

## Resources and shutdown

The four-vCPU VM averaged 79.4% CPU (93.7% peak sampled), with peak
summed stack RSS 1.35 GiB and minimum available memory 5.54 GiB. Disk
free was 3.72 GiB at startup and 3.64 GiB at the last runtime sample.
Measured real-time factor was 0.458. The 106 scans had maximum gaps of
0.200 simulation seconds and 0.968 wall seconds. Raw physics was recorded
at the original rate and then losslessly compressed with decompressed
checksum verification. Total evidence size fell from about 83 to 15 MiB.

The launcher signaled the Nav2 launch parent while Gazebo and the bridge
were still running. Collision Monitor deactivated, cleaned up and
exited normally in this retry. All owned process groups were empty.
The six protected baseline checksums and the accepted Phase 4B, 4D and
4E.2 controller checksums passed before and after execution.

| Acceptance criterion | Result |
|---|---|
| Speed and freshness focused regressions | PASS |
| Accepted native heartbeat, envelopes and braking preserved | PASS |
| Moving-robot common-frame availability | FAIL |
| All eight navigation targets complete | FAIL |
| All three obstacle movements complete | FAIL |
| Column 3 crosses and parks | UNVERIFIED |
| Column 4 parked at endpoint | FAIL |
| Column 7 passage closed | FAIL |
| No unintended contacts in executed interval | PASS |
| Robot avoids displaced parked obstacles | UNVERIFIED |
| Genuine obstacle-driven replanning | UNVERIFIED |
| Intended column 4 and column 7 interactions | UNVERIFIED |
| Robot returned to START | FAIL |
| Exactly nine obstacle collision and visual cylinders | PASS |
| Collision Monitor shutdown and all process groups cleaned up | PASS |
| Protected project and controller integrity | PASS |
