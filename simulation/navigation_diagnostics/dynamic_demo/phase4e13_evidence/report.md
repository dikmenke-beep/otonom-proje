# Phase 4E.13 result

SLAM readiness recovery passed. Stationary conditional-continuation
validation failed at the native warm-start observation gate. No retry,
G1/G2, complete dynamic mission, obstacle motion, GUI or RViz was launched.

The Phase 4E.12 logs confirmed SLAM activation after a failed get_state
reply. Advancing map messages established that SLAM was operational.
The adapter's old loop could only re-query a completed, inactive future,
so the lost reply stayed pending. Phase 15J combines live map and
sensor evidence with navigator lifecycle and simulation warm-up.
Phase 4E.13 retains stricter fresh active replies across all monitored
components, and adds bounded per-request cleanup and controlled re-query.
The original overall readiness deadline and health freshness limit were
preserved. The lost/late response regression passed.

In the live run SLAM returned inactive then active. Live map source
timestamps advanced from 2.2 to 5.4 simulation seconds. The adapter
qualified readiness at 5.484 simulation seconds, with valid common-frame
observations and active SLAM, Nav2, both costmaps, and Collision Monitor.
The immutable Phase 4E.11 library was verified from the live mapping.

The stationary continuation fixture never injected the outage. It
requires the native warm-start window before enabling the stationary
watchdog. The inherited supervisor sleeps 100 ms between polls plus
loop work while the native warm-start helper rejects observed sample
gaps greater than 100 ms. A read-only observation at the supervisor
cadence produced 34 valid snapshots out of 35 checks, but never built
a window longer than two samples and never warmed. A separate read-only
observation of the same running stack at 20 ms polling qualified the
same native warm-up. The faster observation did not write authority
or influence the running supervisor. The supervisor exhausted its
existing deadline before authorizing the fixture. No thresholds changed.
This is an integration sampling limitation, separate from the recovered
SLAM lifecycle service. A diagnostic using the qualified higher
polling cadence remains unverified.

Four vCPUs were maintained. Mean CPU was 79.6%, peak sampled CPU
90.4%, peak summed stack RSS 1.35 GiB, minimum available memory
5.50 GiB and last sampled disk free 3.70 GiB. Real-time factor
was 0.574×. All 353 recorded scans had maximum gaps of 0.200
simulation seconds and 0.785 wall seconds. Evidence was compressed
losslessly and verified. Zero commands or unintended contacts were
recorded. All nine cylinders remained present and the three movable
ones remained at their starting positions. Minimum robot-to-column
center separations were 3.158 m, 2.561 m and 1.836 m.

| Acceptance | Result |
|---|---|
| Bounded SLAM readiness recovery and offline regression | PASS |
| Stationary continuation validation | FAIL |
| Conditional outage injection, recovery and fail-closed live test | UNVERIFIED |
| G1/G2 and complete mission | UNVERIFIED |
| Column 3 crossing, column 4 sustained obstruction, column 7 passage closure | UNVERIFIED individually |
| Causal obstacle-driven replanning | UNVERIFIED |
| Stationary safety and native dispatch inhibition | PASS |
| Resources and scan continuity recorded | PASS |
| Cleanup, Collision Monitor exit and protected checksums | PASS |

All six owned process groups were empty and all six process exit
statuses were zero. Before and after protected checksum evidence
matched. No previous implementation, controller binary or prior
evidence was modified.
