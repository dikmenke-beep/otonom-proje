# Phase 4E.9 native fence and lease epoch

The initial build passed offline tests and failed the isolated native
physics gate at the first lease-open request. One headless physics test
was launched. There were no retries or navigation launches. The source
ordering defect was corrected, unit-tested and built separately. The
corrected binary has not run in Gazebo.

## Native protocol

A boot identifier distinguishes restarts. A monotonic epoch advances
when an open generation is fenced or its lease expires. Requests
carry that boot identifier, epoch, increasing request ID, operation,
column and both source timestamps, in one atomically replaced mailbox.
The authority begins fenced. Old boot/epoch IDs and consumed sequences
cannot dispatch. Open is explicit and requires the previous healthy
stationary fence acknowledgement and current native health.
Fresh renewal is explicit. An outbound/rearm command authored before
the most recent open cannot dispatch. Open does not rearm a column.

In the corrected source the update snapshots the bounded mailbox, takes
the monotonic validation time, expires the lease when necessary,
measures native health, and applies the one request. It supervises
braking/clearance before committing any accepted motion request, then
applies the existing column physics update. A request arriving after
the mailbox snapshot belongs to the next tick. An acknowledged fence
can never coexist with dispatched or active motion in that snapshot.
If a command precedes the fence, it can begin before fence observation;
the fence stays unacknowledged until braking and measured stationary
state are confirmed. The original single-command, swept volume, native
brake, explicit rearm, contact and failure logic remains in the copied
controller.

After physics, the native authority checks actual finite joint velocity,
pose and level/height, and publishes one atomically replaced native
snapshot with boot, epoch, iteration, both clock domains, fence/lease
state, consumed request ID and result, per-column state and measured
speed, in-flight state and independent native health/failure. It requires
all three measured columns stationary and healthy for an acknowledgement.
Missing joint velocity does not become stationary evidence. Lease expiry
does not mask native pose faults in the new status.

A separate fail-closed conditional-continuation decision module checks
native timestamp, receipt age, generation, boot and sequence, stationarity,
health, contact and navigation status. It retains active/pending outage
classification through braking. This decision module passed offline
fixtures. It was not connected to the live mission supervisor because
the prerequisite native run failed. No production continuation was enabled.

## Gates and evidence

The native unit tests passed fence-before/after-dispatch ordering,
boot restart, lease expiry, old epoch, higher unseen sequence and
duplicate/out-of-order rejection. Eighteen decision-layer fixtures
passed, including malformed and stale status, failure under a fence,
pending/active motion and recovery without rearm.

Gazebo started with all three cylinders acknowledged fenced and
stationary, and rejected an old-boot persisted outbound. The first
healthy open request at 0.002 sim s returned stale_request and the test
timed out waiting for opened. The command and native simulation stamps
matched. The first build captured monotonic wall time before reading
the command mailbox, allowing the new command to carry a timestamp
newer than the captured clock. This is a fail-closed ordering defect.
The corrected source takes its validation clock after the mailbox
snapshot, without adding leeway to either freshness limit. The
offline regression covers this interleaving and the separate build
succeeded. This is not evidence of live success.

The tested run accepted no motion. All columns remained stationary, and
minimum observed robot center separations for columns 3, 4, 7 were
3.158 m, 2.561 m and 1.836 m. The stationary robot had no recorded
non-ground contact. The test-only contact box was included for the
negative phase, which was never reached. Normal motion, active braking,
live rearm, contact latching and stopping performance of the new
controller are unverified. Earlier measurements apply only to the
accepted Phase 4E.2 binary.

The VM retained four vCPUs and about 3.7 GiB free disk. No ROS, scan or
navigation process was started and no new full-stack resource or RTF
measurements were made. Gazebo exited zero. New physics logs were
losslessly compressed with decompressed checksum verification.
Every prior protected checksum matched before and after. Both new
binaries have separate checksum manifests and the live-tested build
was not overwritten by the correction.

| Category | Result |
|---|---|
| Native protocol offline regression | PASS |
| Conditional continuation decision offline fixtures | PASS |
| Initial fenced stationary acknowledgement and old boot rejection | PASS |
| Native physical safety gate | FAIL at first lease opening |
| Live motion, braking, explicit rearm, contact latch | UNVERIFIED |
| Corrected build and offline mailbox/clock ordering check | PASS |
| Integrated mission-abort semantics and runtime degraded mode | UNVERIFIED |
| Stationary runtime validation and G1/G2 | UNVERIFIED |
| Complete mission, all triggers, causal replanning | UNVERIFIED |
| Process cleanup, archive and protected checksums | PASS |
