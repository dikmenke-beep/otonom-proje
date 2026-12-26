# Phase 4E.5 odometry and frame consistency

The offline gate passed. The one live diagnostic failed its freshness
gate before accepting G1. It issued no obstacle commands. G1, G2 and live
moving registration are unverified. No further simulation was launched.

## Confirmed source of disagreement

The installed Gazebo Sim 8.15.0 DiffDrive takes the two wheel joint
positions, updates Gazebo Math 7.7.0 odometry every physics update and
publishes the same pose in both odometry and TF. Gazebo Math integrates
the arc exactly for ordinary angular increments and uses a second-order
midpoint step near zero. Wheel radius and separation match the installed
wheel collisions and joints, 0.033 m and 0.160 m. The model and
base_footprint share the declared planar origin. The base_link joint is
vertical and the inertial center offset is distinct. The native journal
records the Burger model entity's world pose. It does not independently
record the link-origin world pose. The first Phase 4E.4 same-time pair
agreed to about 0.00056 mm, effectively ruling out a large fixed planar
origin or lever-arm discrepancy at startup. All matched ROS odometry and
TF poses were numerically identical at their shared timestamps.

The position disagreement combines chassis settling before the first
navigation goal and subsequent encoder/world drift. Independent wheel
TF reconstruction found essentially zero net wheel-derived movement
before the first action while the native model moved backward by
10.98–11.78 mm over the covered intervals. Exact odometry/physics pairs
show 11.48–11.80 mm residual by first action. This rules out a static
coordinate offset as the sole cause. During Phase 4E.4 navigation,
archived wheel rotation implied 2.60447 m forward and −0.31911 rad
yaw, while the native planar increments gave 2.60293 m forward,
1.72 mm net integrated lateral displacement and −0.32887 rad yaw.
Wheel-implied and native motion therefore differ. These aggregate
kinematic residuals are not direct measurements of individual contact
patch slip; the archive lacks those velocities, forces and sub-tick
relative wheel/ground motion. Contacts include powered wheels and
caster. Solver settling, loaded rolling behavior, effective geometry
and physical slip are plausible contributors. Neither slip alone nor
a numerical integration defect was established. The accumulations
also include translation coupled to yaw changes.

| Archive | Matched moving pairs | Max position | Max yaw | Max residual after frozen registration |
|---|---:|---:|---:|---:|
| 4E.2 | 1800 | 17.670 mm | 0.173° | 7.210 mm |
| 4E.3 | 51 | 11.754 mm | 0.118° | 1.593 mm |
| 4E.4 | 1476 | 25.106 mm | 0.627° | 16.978 mm |

Phase 4E.4 covered 2.605 m in the exact-time joined data. World-axis
maximum errors were 21.075 mm X and 13.781 mm Y. Maximum robot-frame
longitudinal and lateral errors were 20.046 mm and 19.820 mm. The last
pair had 20.985 mm X, 13.781 mm Y, 15.410 mm longitudinal and
19.820 mm lateral disagreement. Segment maxima were 25.106 mm
straight, 24.387 mm rotation, 25.052 mm acceleration and 25.102 mm
deceleration. The segment labels are descriptive bins derived from
archived odometry twist and finite differences, with acceleration
and deceleration taking precedence. Twelve consecutive exact pairs
violated the old registration's 25 mm position gate around shutdown,
spanning 220 simulation ms or 514 ms between ROS receipts.

The plotted traces and matched CSVs use odometry, TF and native
physics only where all three have the same timestamp. Wheel rotation
is reconstructed from wheel-link TF using the URDF joint orientation.

## Safety responsibilities and correction

- Physical obstacle safety is evaluated inside Gazebo from fresh native
  robot/cylinder geometry and an independently expiring adapter lease.
  Native speed and swept-volume supervision, braking, contacts and
  latched failure do not use wheel odometry to estimate position.
- Goal association is an action UUID, predecessor success, mission
  stage and relevant fresh plan decision. A common rigid registration
  is necessary only where the navigation plan is compared with native
  obstacle geometry. The adapter had coupled absolute odometry
  agreement to all common-frame health, which made accumulated encoder
  drift appear to be loss of world observations.
- Causal attribution needs a verified environment-only coordinate
  conversion for trajectories, LiDAR and costmap cells. Local pose
  agreement does not certify a distant feature. A conservative rigid
  conversion error bound at range R uses translation error plus
  2R sin(|yaw error|/2). Combining the Phase 4E.4 post-registration
  maxima gives about 55 mm at 3.5 m. This is an archive-derived
  conservative bound from separate maxima and excludes SLAM/costmap
  uncertainty. No full-mission causal certificate was established.

The diagnostic latches one private planar registration before the
first goal, after a stable 0.5 simulation-second window, bounded by
the original nominal alignment checks. It then holds that transform
fixed and still rejects residuals beyond 25 mm or 0.035 rad.
It keeps the same single TF ingestion path, source alignment and
500 ms watchdog. Offline regression passed all 11 checks and all
3,327 available moving pairs. Largest gap between valid recorded
pairs was 353 wall ms. This is an archive receipt metric and cannot
reconstruct full DDS, Gazebo delivery or executor scheduling. The
unchanged 0.10 m/s limit and roundoff handling still apply. The native
0.602/0.631 m envelopes retain the 0.50 m floor, 50 mm existing
uncertainty allowance and 0.20 m/s² braking. No allowance was added
and no native binary was changed. Ground truth stayed inside the
environment process and evidence. Diagnostic mode did not grant a lease
or issue obstacle commands.

## Live diagnostic

The private registration was latched at 16.660 simulation seconds,
with X translation −2.0099749 m. The largest subsequent accepted
stationary registered residual was 0.457 mm across 1,268 validations.
The supervisor stopped at 17.85 simulation seconds before either goal
was accepted. During the terminal clock/native freshness outage it
measured 804.4 ms since last valid observation. The 500 ms threshold
was unchanged. Maximum observed heartbeat and adapter-loop gaps were
811.2 and 780.8 wall ms respectively; the heartbeat still showed a
stale ROS clock at the termination poll, with stale native bracket
reported shortly afterward. Root cause of the scheduling/transport
gap is unisolated. There was no observed position-limit violation in
this run and no moving-navigation validation. TF insertion from callback
entry took at most 2.77 wall ms.

No contact fault was recorded. Minimum center separations were 3.158,
2.561 and 1.836 m for columns 3, 4 and 7. Nine collision and nine visual
cylinders were present. CPU averaged 76.9% (peak 92.7%) on four vCPUs,
minimum available RAM was 5.66 GiB, peak stack RSS 1.35 GiB, and free
disk went from 3.65 to 3.49 GiB. Real-time factor was 0.411×. There were
90 scans with max gaps of 0.200 sim s / 1.092 wall s. The new physics logs
were compressed and verified against their pre-compression digests.

Collision Monitor exited normally and all owned process groups were
empty. The interrupted diagnostic Python client logged a duplicate
rclpy context shutdown error after cancellation. All six protected
baseline hashes and all three accepted controller hashes passed before
and after.

| Acceptance | Status |
|---|---|
| Archived trajectory reconstruction and offline regression | PASS |
| Safety budgets and accepted native lease/physical failure design retained | PASS |
| Focused live G1/G2 diagnostic | FAIL |
| G1 and G2 goal results | UNVERIFIED |
| Live moving-frame agreement and live plan association | UNVERIFIED |
| Live common-frame freshness | FAIL |
| Obstacle dispatch inhibited, nine cylinders, no unintended contacts | PASS |
| Collision Monitor and process-group cleanup | PASS |
| Error-free diagnostic Python shutdown | FAIL |
| Baseline and controller integrity | PASS |
| Full dynamic mission and causal replanning | UNVERIFIED, outside this phase |
