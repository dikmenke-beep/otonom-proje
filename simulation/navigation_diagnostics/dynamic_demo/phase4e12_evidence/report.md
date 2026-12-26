# Phase 4E.12 result

**Stationary integration gate failed.** One headless stationary stack
ran. The adapter's 75-second readiness gate expired with an outstanding
SLAM Toolbox lifecycle request. Its last common-frame observation was
valid, and planner, controller, BT navigator, both costmaps and
Collision Monitor reported active. SLAM Toolbox logged a failed
response to /slam_toolbox/get_state. The inherited readiness loop
only issues another request if the prior future is completed and
inactive. A lost response leaves that future pending until the outer
readiness timeout. The test never reached the controlled outage
injection. No readiness condition was bypassed and no run retried.

## Implemented

The dispatch-inhibited diagnostic launcher uses the original online
navigation stack, mission entry and planner/controller overlays with
the unchanged Phase 4E.11 native binary. The supervisor reads native
status, checks the boot, epoch, timestamps and sequencing, and uses
the accepted warm-start observation window. Entry into experimental
degraded mode requires acknowledged native fencing, stationary columns,
no request mailbox or consumed/pending/in-flight command, invalid
motion lease, healthy native state, no physical failure and fresh
navigation health. The inherited continuation policy preserves the
active/pending case in offline testing. Evidence writing remains
bounded and separate. A production publisher of epoch-bound dynamic
commands was not enabled before the diagnostic gates, and full
active-motion integration remains unverified.

All eight focused Python fixtures passed. Live process memory maps
verified the immutable Phase 4E.11 library, SHA-256
301c10d2ddd47ec40c98cc50a65f842be9cfbc6cf6770be33f02856a311b1a12,
ELF build ID 27258dc71252388a07508e7054ef152d00261916. Native
status showed all three columns WAITING, healthy and stationary in
acknowledged fenced epoch 1, with invalid lease, command high-water 0
and no in-flight commands. No goal or obstacle command was sent.
There were nine collision and nine visual cylinders, zero unintended
contacts and zero measured obstacle joint speed. Minimum center
separations were 3.158 m, 2.561 m and 1.836 m for columns 3, 4 and 7.

On four vCPUs, CPU averaged 79.3% and peaked at 86.9%. Peak summed
stack RSS was 1.36 GiB, minimum available memory 5.52 GiB, and free disk
was approximately 4.1 GiB at startup and 3.86 GiB in the last runtime
sample. Observed real-time factor was 0.613 and 226 scans were recorded
with maximum gaps of 0.200 simulation seconds and 0.620 wall seconds.
Physics evidence was compressed after analysis with decompressed
checksums verified.

Collision Monitor exited normally and all process groups were empty.
The adapter exited nonzero as expected for the readiness failure.
Before/after checksums matched for all protected files and controller
libraries. No C++ source or binaries were changed, and no stationary
physics suite was repeated.

| Acceptance category | Status |
|---|---|
| Python diagnostic integration regressions | PASS |
| Runtime conditional continuation and recovery | UNVERIFIED |
| Stationary validation | FAIL, missing SLAM lifecycle response |
| G1/G2 navigation and dynamic trigger readiness | UNVERIFIED |
| Complete autonomous mission | UNVERIFIED |
| Column 3 crossing and parking | UNVERIFIED |
| Column 4 movement and parking | UNVERIFIED |
| Column 7 movement and parking | UNVERIFIED |
| Genuine obstacle-driven replanning | UNVERIFIED |
| Stationary physical safety and native dispatch inhibition | PASS |
| Resource usage and scan recording | PASS |
| Process cleanup and project integrity | PASS |

No G1/G2, full mission, GUI or RViz process was launched.
