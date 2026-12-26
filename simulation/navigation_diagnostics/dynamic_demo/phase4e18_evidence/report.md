# Phase 4E.18 focused dynamic gate

**FAIL before autonomous authorization.** One headless focused
G1–G3 stack was launched with only column 3 eligible. The supervisor
stopped it during readiness/preflight before the mission client or
any obstacle command was issued. No retry or full mission was launched.

The Python adapter is the single writer of the native mailbox.
Requests carry the existing boot, epoch, command sequence, monotonic
wall and simulation timestamps. The active command is recognized by
native acknowledgement, not by a plan snapshot. The combined adapter
checks continue to require fresh native observations, odom speed,
navigation TF, sensors/costmaps and lifecycle health. Only an identified
plan or experimental registration gap can enter projection-only mode,
and only alongside a healthy leased native moving state, verified
action identity, no conflicting motion, and the preserved bounded
handoff. Required loss fences, stops renewal and records an active
outage for existing fail-closed supervision. Fresh associated plans
remain mandatory for initial dispatch; no automatic rearm was added.
Causal evidence is suppressed during projection-only continuation.
The focused and full launcher modes are separate gates. The full
path has not been run or validated.

Fifteen focused offline fixtures passed for mailbox encoding, positive
and negative moving proof, plan-only classification, fresh required
observations, identity, lease, failure, outstanding motion, speed and
handoff. These are not live evidence of the new exception. Existing
Phase 4E.11 physics and Phase 4E.14 stationary evidence were reused.

The live stack established valid context and an acknowledged healthy
stationary fence. At the abort, the latest accepted native sample was
447.54 wall ms old and the adapter's odometry receipt was 434.53 ms old,
both beyond their existing 400 ms bounds. Common context age was
431.95 ms; its rejection reason was stale_native_bracket. The adapter
heartbeat itself was 58.63 ms old and the clock receipt 117.48 ms old.
The native proof was null and the independent odometry receipt check
made navigation health false, so the supervisor chose CRITICAL_ABORT
even before the general 500 ms limit. Maximum native poll gap was
36.84 ms; maximum recorded adapter loop gap was 315.49 ms. The trace
does not isolate the reason for the underlying input interruption.
The controller remained fenced in epoch 1 with no lease or command
and all three columns showed zero joint speed through shutdown.

Nine collision and nine visual cylinders were observed, with no
unintended contacts. No goal was accepted, no column moved, and
crossing, parking, handoff, projection-gap continuation and causal
replanning remain unverified. No fallback was attempted.

Four vCPUs and about 3.9 GiB available disk were verified. Host CPU
averaged 78.8% and peaked at 92.1% sampled, peak summed stack RSS was
1.35 GiB, and the measured native real-time factor was 0.587×. The
100 scans had maximum gaps of 0.200 simulation seconds / 0.633 wall
seconds. Physics logs were compressed losslessly with decompressed
checksums verified. Collision Monitor exited normally, every owned
group was empty and all six process statuses were zero. The six
baseline file checksums and all prior accepted controller-library
checksums matched before and after. The live mapping matched the
unchanged Phase 4E.11 library. No C++ code was written or rebuilt.

| Criterion | Result |
|---|---|
| Focused Python policy regressions | PASS |
| Focused headless live gate | FAIL |
| Fail-closed on missing required observations | PASS |
| G1/G2/G3 action outcomes | UNVERIFIED, no goals sent |
| Authorized column 3 dispatch, crossing and parking | UNVERIFIED, no request sent |
| Bounded live goal handoff and projection-only continuation | UNVERIFIED |
| Complete mission and column 4/7 outcomes | UNVERIFIED, gated off |
| Genuine obstacle-driven replanning | UNVERIFIED |
| Executed stationary safety, resources, shutdown and integrity | PASS |
