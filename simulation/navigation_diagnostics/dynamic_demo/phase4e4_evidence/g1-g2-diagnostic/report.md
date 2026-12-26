# Phase 4E.4 result

The offline replay gate passed. The live diagnostic failed during G2,
so the full dynamic mission was not launched. This phase started one
headless diagnostic and made no retry.

## Synchronization correction

The Phase 4E.3 adapter journal and ROS TransformListener each owned
their own TF subscription. In the single-threaded spin loop they
advanced independently. The confirmed discrepancy was 21.380 s in
the journal versus 21.280 s in the buffer. Different QoS and callback
queues existed, but the recordings cannot isolate the scheduling cost
of each. The adapter also compared the latest causal Gazebo pose
against an older common-time TF. The corrected adapter uses one
TF ingestion path per topic, publishes availability after insertion
and compares Gazebo and ROS at a common source timestamp with bounded
linear position and shortest-arc yaw interpolation. Safety thresholds,
controller binaries, publishers and navigation configuration were
preserved.

The gate retained all 22 accepted Phase 4E.3 assertions and added
tests of delay, duplicate and out-of-order input, static TF, missing
data, interpolation, age, invalid numbers, pause and resume. The
Phase 4E.2 moving archive supported 2,293 of 2,294 probes (289 ms
maximum reconstructed wall gap). The Phase 4E.3 failure interval
supported 33 of 34 probes (342 ms). ROS receipt order was replayed.
The native archive lacks per-tick transport arrival timestamps, so
these results do not guarantee live availability. Phase 15J archive
contents did not include comparable native poses.

## Diagnostic results

| Goal | Accepted (simulation seconds) | Terminal record (simulation seconds) | Outcome |
|---|---:|---:|---|
| G1 | 20.337 | 37.798 | PASS, status 4 and error 0 |
| G2 | 37.808 | 49.890 | FAIL, supervisor interruption with no terminal Nav2 status |
| G3, G4, G5, G6, G7 and START | | | No goal sent |

The recorded movement window was 29.553 simulation seconds and the
robot traveled 2.607 m. The validator accepted 30,889 of 31,250 moving
snapshots (98.84%). Maximum observed invalid interval was 524 ms.
At termination the supervisor measured 539 ms since the last advancing
valid observation. Maximum accepted common-stamp age was 100 ms
simulation time, with a 16 ms native bracket and 1 ms controller
sample age. Maximum accepted position and yaw disagreement were
24.996 mm and 0.632 degrees. TF insertion took at most 2.823 ms
from callback entry. This metric excludes DDS and executor waiting
before callback entry. Maximum adapter loop gap was 91.8 ms. Across
1,846 observed heartbeat samples the largest publication gap was
127.7 ms.

The terminal failure was same-time position disagreement, not the
former split-buffer problem. Independent reconstruction from raw
physics and TF shows 11.49 mm near G1 start, 20.29 mm at G1
completion, 25.005 mm at 49.620 s and 25.106 mm at 49.840 s.
The yaw error at 49.840 s was 0.559 degrees. Twelve exact-timestamp
pairs near shutdown exceeded 25 mm. The unchanged spawn transform
does not keep this observed odometry/world discrepancy under the
consistency bound. The physical contributors to that drift have not
been isolated. Earlier transient native bracket and TF-age
rejections recovered without terminating the run.

No obstacle command was sent. Columns 3, 4 and 7 remained stationary
at their approved starts. Minimum robot-to-cylinder center
separations were 1.390, 2.513 and 1.824 m, respectively. There were
zero unintended contacts and exactly nine collision and nine visual
cylinders. Dynamic crossings, passage closure, avoidance of
displaced obstacles and obstacle-driven replanning remain
unverified in this phase.

The four-vCPU VM averaged 83.4% CPU and peaked at 93.7% sampled
CPU. Peak summed stack RSS was 1.35 GiB. Minimum available memory
was 5.60 GiB. Free disk was 3.70 GiB at startup and 3.49 GiB in
the final runtime sample. Real-time factor was 0.408. The 250 scans
had maximum gaps of 0.200 simulation seconds and 0.995 wall seconds.
Lossless compressed physics logs were checked against their original
SHA-256 digests. Collision Monitor exited normally and all process
groups were empty. The six protected baseline files and three
accepted controller libraries passed checksums before and after.

| Acceptance criterion | Result |
|---|---|
| Coherent TF ingestion and same-time offline replay | PASS |
| Prior regression and native safety protections retained | PASS |
| G1 autonomous diagnostic | PASS |
| G2 autonomous diagnostic | FAIL |
| Live common-frame watchdog availability | FAIL |
| No unintended contact, dispatch inhibited for diagnostic | PASS |
| Complete dynamic mission and return to START | UNVERIFIED, gated off |
| Three deployed obstacle behaviors and causal replanning | UNVERIFIED, gated off |
| Cleanup, Collision Monitor and integrity | PASS |
