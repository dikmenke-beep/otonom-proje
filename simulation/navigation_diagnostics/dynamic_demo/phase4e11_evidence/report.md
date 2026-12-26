# Phase 4E.11 stale-request diagnosis

The cold rejection was reproduced and its failed predicate recorded.
A startup sequencing correction passed one warm handshake confirmation
and one isolated native physics validation. Navigation integration,
G1/G2, full mission and GUI were outside this phase and were not started.

## Library and timestamp identity

Phase 4E.10 used the bare SDF filename libcolumn_motion.so and
replaced GZ_SIM_SYSTEM_PLUGIN_PATH with the one build-corrected directory.
The resource path was the installed TurtleBot model directory. Inspection
found the project controller copies in separate build directories and
none in the inspected ~/.gz or /opt/ros/jazzy trees. The historical run
did not record process maps, so its loaded inode cannot be certified
retroactively. Phase 4E.11 used the same bare-filename lookup pattern and
recorded live /proc/PID/maps plus inode, absolute resolved path and ELF
build ID on each run. The instrumented build was mapped at
/home/rosuser/navigation_diagnostics/dynamic_demo/phase4e11/build/libcolumn_motion.so,
SHA-256 301c10d2ddd47ec40c98cc50a65f842be9cfbc6cf6770be33f02856a311b1a12,
ELF build ID 27258dc71252388a07508e7054ef152d00261916. It retained the
corrected mailbox-before-validation-clock order and all freshness rules.

Python time.monotonic_ns reports clock_gettime(CLOCK_MONOTONIC) here.
The direct Python CLOCK_MONOTONIC comparison followed the first sample
by 1,639 ns. C++ Wall casts std::chrono::steady_clock::now() to signed
64-bit nanoseconds. The instrumented native CLOCK_MONOTONIC check
performed after the decision followed the sampled wall value by
40,260 ns. The measured values agree with one reference epoch and
units. The serialized decimal wall token 10564392352827 matched the
parsed integer exactly. Simulation seconds are a separate double field.
The client writes to a temporary sibling and atomically replaces the
mailbox. The bounded line reader snapshots the mailbox before sampling
the native validation clock.

## Confirmed cause and correction

The first lease-open request was authored at the initial fenced status
at 0.002 simulation seconds. The native wall value after the mailbox
read was 10564612365947 ns. The signed age was 220013120 ns. Wall time
was positive and not in the future, but exceeded the allowed 200000000
ns by 20013120 ns. Request and native simulation time were both 0.002 s.
All simulation predicates passed. About 219.847 ms elapsed after atomic
publication completion before the native wall sample. The controlling
update advanced essentially no simulation time during the cold interval.
This confirms age at decision as the reason for rejection. It does not
identify which Gazebo startup activity or host scheduling event caused
the cold update gap.

Only the diagnostic and fixture launch sequence changed. The client
now waits until acknowledged, healthy stationary native samples advance
over at least 0.20 simulation seconds and 100 wall milliseconds.
Repeated samples do not count. A sample gap above 100 ms resets the
window. Only after this window does the client author the first open
request. The native controller's 200 ms age bound and existing
simulation and future limits are unchanged. All five offline regression
checks passed, including replay of the exact recorded old request and
the original rejection predicates.

## Live gates

The one warm confirmation opened at 0.221 simulation seconds with
649432 ns wall age and 0.001 s simulation age. An explicit fence
returned it to a healthy acknowledged stationary state. The deliberately
stale and future-dated opens were rejected at +301724733 ns and
−299155846 ns respectively. No movement request was sent during
either handshake, apart from previous-boot replay fixtures that were
rejected before dispatch.

The one isolated physics run passed all twelve recorded checks.
It exercised previous-boot, old epoch, stale current-epoch and duplicate
rejection, authorized outbound, independent lease expiry, measured
stationary fence acknowledgement after braking, explicit rearm,
and contact failure latching. Motion began at 0.604 sim s. Expiry
braking began at 1.233 sim s, and the column reached HELD at 1.633 sim s.
It stopped in 0.400 sim s over 15.96 mm, inside the 0.403 s and
16.2 mm test limits. Reopen left it held until explicit rearm at
2.083 sim s. The test block intentionally contacted column 3 at
6.600 sim s. Failure latched, the fence did not acknowledge healthy
stationarity, and a later open was rejected. No unexpected contact was
recorded. Minimum center separations from the stationary robot were
3.158, 2.561, and 1.836 m for columns 3, 4, and 7. No column 4 or 7
trajectory was exercised.

All processes exited and all three Gazebo exits were zero. Four vCPUs
and approximately 3.7 GiB free disk were verified. New physics logs
were losslessly compressed and decompressed checksums verified. All six
baseline files and previously accepted controller checksums passed
before and after, including both Phase 4E.9 builds. The instrumented
binary has its own verified checksum.

| Acceptance category | Result |
|---|---|
| Mapped diagnostic library identity | PASS |
| Historical Phase 4E.10 mapped library identity | UNVERIFIED |
| Exact cold rejection and clock path | PASS |
| Warm startup regression and stale/future rejection | PASS |
| Warm handshake confirmation | PASS |
| Isolated native physics, braking budget, rearm and contact latch | PASS |
| Navigation, conditional continuation integration and full mission | UNVERIFIED, not run |
| GUI exclusion, cleanup and protected integrity | PASS |
