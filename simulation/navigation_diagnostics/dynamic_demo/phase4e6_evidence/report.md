# Phase 4E.6 result

The offline checks passed. The focused stationary runtime stress gate
failed. No moving diagnostic or full mission was launched. This phase
ran one stationary stack and made no retry.

## Phase 4E.5 failure reconstruction

The terminal freshness failure was an absence of newly validated
common-frame observations, rather than a pose disagreement. At the
last accepted frame, the native pose was stamped 17.838 simulation
seconds, ROS odometry 17.840, and the matched TF time was 17.820.
The native pose, odometry and ROS clock callbacks had been received
about 51.15, 9.12 and 1.06 wall milliseconds before validation,
respectively. The valid clock source stamp was 17.841.

The adapter received a later clock stamp of 17.851 at monotonic
554.685174 s. No newer clock reception was recorded in the final
heartbeat at 555.466027 s, where that reception was 780.85 ms old.
The frame loop recorded a 780.75 ms gap adjacent to this interval.
The supervisor polled 14.27 ms after that heartbeat and stopped
804.41 ms after last advancing validation. The next observed
simulation tick was 17.852 and validation rejected a stale native
bracket. The fresh heartbeat did not refresh observation age.

The Phase 4E.5 trace did not include independent source publication
times, middleware enqueue times, native transport delivery across the
gap, or thread scheduling instrumentation. Clock and simulation
progress were sparse at adapter receipt, and the adapter loop was
delayed. This confirms the local freshness failure and excludes
position disagreement or republished heartbeat as its cause. It
does not distinguish Gazebo timing, bridge/DDS delivery, VM scheduling
or CPU and filesystem blocking as the origin. Mean CPU does not rule
out short scheduling stalls.

The code inspection confirmed that CDR serialization, buffered writes,
periodic flush, frame journal serializing and costmap projection were
on the same execution path as observation processing. This is avoidable
contention, but the archive does not show which call occupied the
780.75 ms gap.

## Change and offline gate

A local bounded writer thread now owns CDR encoding, journal encoding
and buffered evidence writes. Enqueue is nonblocking and overflow
or writer failure terminates the adapter. It cannot publish or refresh
watchdog state. One serial TF ingestion owner remains. The watchdog
uses the same validation timestamp and heartbeat file with the same
clock-domain bounds. The diagnostic skips causal-grid projection after
readiness and retains recorded ROS streams and plan/action checks.
An independent Gazebo-side lease remains unchanged and obstacle
dispatch is inhibited. The moving preflight requires a valid frame
and a frozen registration before opening navigation.

The 11 new offline checks passed. They exercise delayed clock and
native/TF input, stale heartbeat, a continuous outage, repeated or
invalid observations, and enqueue under a deliberately blocked
serializer. The accepted controller suspension test and the 11
Phase 4E.5 registration checks covering all 3,327 archived moving
pairs were retained. The blocked serializer producer enqueued 100
records in about 0.30 ms. This does not establish isolation from all
Python contention or whole-VM scheduling delays. The diagnostic
client now uses idempotent ROS context shutdown; a repeated-shutdown
regression passed with the installed rclpy.

## Stationary stress result

Before stopping, two of three planned writer stalls ran, with a
324.3 ms maximum worker service interval and peak occupancy 293
of 2,048 entries. The two attempted stalls were during startup,
before the post-readiness gate window. The run reached readiness
but missed its continuous observation requirement. The supervisor
observed a 619.7 ms age since the last advancing validation. The
last heartbeat was 20.2 ms old and its clock receipt 10.5 ms old.
The final invalid frame had native pose 7.857 sim s and odometry
7.860 sim s but inserted odom TF at 7.780 sim s. Over the terminal
interval 99 frames rejected a stale native bracket and five
rejected the common TF age. Native poses and ROS clock were still
arriving. Slow source progress and the lagging TF edge made the
native bracket needed for time-aligned validation too old in wall
time. The trace does not establish a single cause upstream of the
adapter.

Terminal sampled DDS source-to-receipt maxima were 0.70 ms for
clock, 54.32 ms for multiplexed TF and 1.72 ms for odometry. These
are middleware receipt measurements, separate from simulation source
ages and callback execution. Maximum adapter loop gap was 72.5 ms,
TF insertion from callback entry 2.99 ms and measured receive
callback work 25.8 ms. The terminal interval was not an 805 ms
callback stall like the Phase 4E.5 trace. No moving frame ages or
registered odometry errors were measured. At startup, the observed
stationary frame position error was at most 4.86 mm.

On four vCPUs, CPU averaged 80.4% and peaked at 94.2%. Peak stack
RSS was 1.35 GiB, minimum available memory 5.60 GiB, and final
sampled free disk 3.62 GiB. Real-time factor was 0.250×. Forty
scans had maximum gaps of 0.200 simulation seconds and 1.132 wall
seconds. Physics evidence was compressed and verified against its
decompressed SHA-256 digests.

No robot action, obstacle command or unintended contact was
recorded. There were nine obstacle cylinders. Collision Monitor
and every owned process group shut down. All six protected baseline
checksums and all three accepted controller checksums matched
before and after testing. No causal replanning or new spatial
conversion certificate was established.

| Criterion | Result |
|---|---|
| Offline timeline, queue and freshness regressions | PASS |
| Exact upstream cause of the Phase 4E.5 outage | UNVERIFIED |
| Accepted registration offline regressions and safety budget | PASS |
| Stationary runtime stress and bounded common-frame availability | FAIL |
| Runtime stale-observation watchdog termination | PASS |
| G1/G2 action and plan association and moving frame agreement | UNVERIFIED |
| Nine cylinders, obstacle dispatch inhibited and no unintended contacts | PASS |
| Collision Monitor, process cleanup and project integrity | PASS |
| ROS idempotent shutdown regression | PASS |
| Full dynamic mission and causal replanning | UNVERIFIED |
