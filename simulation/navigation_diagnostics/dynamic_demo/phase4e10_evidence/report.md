# Phase 4E.10 corrected native validation

**Native physics gate failed.** The corrected Phase 4E.9 library matched
the requested SHA-256 before and after. No binary or accepted source was
modified. One isolated headless native test ran with the corrected
library directory configured for Gazebo plugin discovery.

Source and compiled call ordering show the bounded mailbox read before
the monotonic validation-clock sample, then the epoch/freshness decision.
The existing request bounds remain unchanged, including rejection of a
future wall stamp or one more than 200 ms old and the existing simulation
age and lead checks. This establishes the ordering in the file supplied
for testing. The running process did not separately record a loaded ELF
mapping or its exact wall-clock predicate inputs.

Gazebo acknowledged the startup fence in epoch 1 with three healthy
stationary WAITING columns, and returned obsolete for the previous-boot
outbound fixture. The first current-boot open request, sequence 1, was
logged as stale_request at 0.002 simulation seconds. No acceptance
arrived before the gate timeout. The sent simulation stamp matched the
logged tick at the precision available. The decision log omits the
monotonic comparison time, so the rejected freshness predicate and the
reason this happened on the corrected build are unverified. The prior
pre-read sampling explanation alone does not account for this run.

All columns stayed WAITING with zero measured joint speed, initial and
final status fenced with lease invalid, and zero unintended contacts.
Robot-to-column center minima for columns 3, 4 and 7 were 3.158 m,
2.561 m and 1.836 m. Nominal surface clearances using the 0.15 m robot
radius and a 0.15 m cylinder radius were 2.858 m, 2.261 m and 1.536 m.
The approved motion paths were not executed. No braking distance,
stopping time or contact-latch result was measured.

The four-vCPU host reported about 3.7 GiB free before and after. The
native timestamp interval averaged 0.448 simulation seconds per wall
second. No CPU, memory or scan continuity measurements were recorded
for the isolated Gazebo-only fixture. Gazebo exited with status 0 and
no matching process remained. Physics logs were compressed losslessly
after the audit and verified by decompressed SHA-256. The six baseline
files and all prior controller libraries passed checksums before and
after. The existing supervisor's behavior was preserved because
integration was gated on a passing native physics run.

| Category | Result |
|---|---|
| Checksums and corrected binary mailbox order | PASS |
| Initial safe stationary fence and previous-boot rejection | PASS |
| First valid native lease opening and overall native gate | FAIL |
| Current-epoch stale rejection fixture, stale-epoch and duplicate tests, fence races after opening | UNVERIFIED |
| Normal motion, heartbeat braking, stopping budget, rearm, moving health and contact latching | UNVERIFIED |
| Conditional continuation integration and stationary runtime | UNVERIFIED |
| G1/G2 and complete dynamic mission | UNVERIFIED |
| Obstacle interactions, missed trigger opportunities and causal replanning | UNVERIFIED |
| No unintended contact in the executed fixture, shutdown and integrity | PASS |

No retry, stationary integration, G1/G2 test, complete mission, GUI or
RViz was launched.
