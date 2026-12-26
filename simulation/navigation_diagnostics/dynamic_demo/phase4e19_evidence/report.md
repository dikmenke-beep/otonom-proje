# Phase 4E.19 single-obstacle demonstration

One headless attempt passed startup readiness and native warm-start qualification. The supervisor then aborted with `Unverified native command mailbox` before the first NavigateToPose goal was accepted. There was no retry.

The separate Python implementation permits only column 4 outbound during G4 to G5, preserves the fresh relevant plan requirement, and removes the G2 to G3 handoff. The other eight cylinders are stationary in the experiment. The original navigation stack and validated Phase 4E.11 controller were reused. The startup gate waits for recovery inside its existing deadline while the controller is positively verified fenced and stationary. No freshness limit was changed. All 12 focused offline regressions passed.

## Observed blocker

At the failing poll, the mailbox contained lease renewal 8 and the supervisor had no compatible native snapshot with which to verify it. Gazebo acknowledged the renewal at 23.317 simulation seconds. The latest recorded supervisor heartbeat was at 23.280 simulation seconds. Their 37 ms difference exceeds the existing 15 ms allowable native lead. The timing is consistent with native acknowledgement advancing ahead of the heartbeat used by the supervisor. The raw rejected snapshot was not captured, so its exact rejection predicate cannot be confirmed. ROS clock and odometry receipt ages were approximately 50 ms and 79 ms. The Phase 4E.18 startup freshness failure did not recur in this attempt.

| Category | Result | Evidence |
|---|---|---|
| Single-column implementation and offline regressions | PASS | 12 passing cases, mailbox restricted to column 4 outbound for motion |
| Startup and native warm-start | PASS | Mission authorization recorded before abort |
| Complete autonomous mission | FAIL | Supervisor aborted before first accepted action |
| G1, G2, G3, G4, G5, G6, G7 and return to START | UNVERIFIED | No accepted mission action |
| Column 4 movement and permanent parking | UNVERIFIED | No outbound dispatch, cylinder remained at its initial position |
| Columns 3 and 7 stationary | PASS | Zero observed travel, both still at initial positions |
| Cylinder count | PASS | Nine obstacle collision cylinders and nine visual cylinders |
| LiDAR and costmap interaction, remaining-path obstruction, same-goal alternative, and causal replanning | UNVERIFIED | No obstacle movement or navigation action |
| Fail-closed startup safety and physical contacts | PASS | No unintended contacts or obstacle motion, final native state fenced and stationary |
| Safety during coordinated motion | UNVERIFIED | Run ended before navigation and obstacle motion |
| Resources | PASS | Four vCPUs, 77.4% mean CPU, 92.7% peak sample, 1.35 GiB peak stack RSS, 3.74 GiB free at last sample, 0.584 real-time factor, 113 scans with maximum gaps of 0.20 s simulation and 0.515 s wall time |
| Process cleanup | PASS | All launched process groups empty, mission process interrupted during Python import |
| Protected project files | PASS | Six baseline files and six controller artifacts matched their checksums before and after execution |

Closest observed robot-to-column-4 center separation was 2.561 m, with nominal surface clearance of 2.261 m during the stationary interval. There was no action-window duration or robot travel measurement. Compressed native physics traces have a decompressed-content SHA-256 manifest.
