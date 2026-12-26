# Phase 4E.20 single-obstacle execution

The single headless attempt passed preflight and aborted before G1 acceptance. The native command log contains zero requests. No retry was run.

Phase 4E.19 opened the lease upon obtaining valid context and then renewed it every 40 ms regardless of stage. The Phase 4E.20 adapter previews the existing trigger checks before opening the lease and rechecks eligibility before dispatch. It fences an unused open lease if eligibility is lost, and fences again after successful parking. Only column 4 outbound is allowed. The supervisor validates mailbox identity and ordering against fresh boot-bound native status independently of ROS pose projection. The original 15 ms projection limit and native command freshness checks remain in place. The focused gate passed 22 cases including the recorded 37 ms clock difference, early-stage lease inhibition, stale plans, missing or stale native status and stale mailbox epochs.

At termination the exact native predicate was `native_wall_age_outside_0_to_400_ms`. The actual rejected snapshot was sequence 20060 at 20.060 simulation seconds, epoch 1, acknowledged fenced, lease closed, request ID zero, and all cylinders stationary. Its wall age was 745.34 ms. At the supervisor check, heartbeat age was 710.91 ms, clock receipt age 714.09 ms, odometry receipt age 739.49 ms, and last valid cross-frame observation age 738.38 ms. Navigation health was unverified at that check. The existing stationary continuation rule correctly failed closed. The concurrent gaps do not establish their upstream cause. The Phase 4E.19 unverified lease renewal did not recur.

| Category | Result | Evidence |
|---|---|---|
| Deferred lease and mailbox regressions | PASS | 22 cases |
| Preflight | PASS | Mission authorized, preflight real-time factor 0.482 |
| Lease closed during observed startup | PASS | Request ID zero and empty command log |
| Lease closed through G4 and activation at G5 | UNVERIFIED | No accepted navigation goal |
| Autonomous mission | FAIL | Supervisor aborted before G1 acceptance |
| All eight target results | UNVERIFIED | No mission action events |
| Column 4 motion and parking | UNVERIFIED | Stayed at (0.0, 1.1) |
| Other cylinders stationary and cylinder count | PASS | Zero observed dynamic cylinder travel, nine cylinder collisions and visuals |
| LiDAR obstacle interaction, costmap changes, alternative route and causal replanning | UNVERIFIED | No motion or navigation |
| Physical safety during the observed interval | PASS | Zero unintended contacts, minimum robot-to-column-4 center separation 2.561 m |
| Coordinated moving safety | UNVERIFIED | No coordinated motion |
| Resource guards | PASS | Four vCPUs, 77.2% mean CPU, 90.4% peak sample, 1.35 GiB peak stack RSS, 3.73 GiB free at final sample |
| Process cleanup | PASS | All launched groups empty |
| Error-free shutdown | FAIL | Mission exited 1 with an rclpy duplicate context shutdown after interruption |
| Project integrity | PASS | Six protected baseline files and six controller artifacts matched both checks |

Recorded real-time factor was 0.476. There were 101 scans, with maximum source simulation and wall receipt gaps of 0.200 s and 0.883 s respectively. Native physics logs were compressed after analysis and verified against their original SHA-256 digests.
