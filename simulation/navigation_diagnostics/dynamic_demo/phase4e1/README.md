# Phase 4E.1 stationary ROS and Gazebo integration

Run from the workspace root into a new evidence directory:

```sh
dynamic_demo/phase4e1/run.sh dynamic_demo/phase4e1_evidence/new-stationary-run
source /opt/ros/jazzy/setup.bash
python3 -B dynamic_demo/phase4e1/verify.py dynamic_demo/phase4e1_evidence/new-stationary-run
```

The stack generates a private Phase 4D world and places the installed Burger
at the original spawn. It loads the accepted Phase 4D shared library,
the original sensor bridge, online SLAM, the original Nav2 launch and
parameters, and the reference process-specific planner/controller overlays.
It starts no mission or navigation client. The adapter is an obstacle-only
request writer and does not publish drive or navigation messages.

The stationary harness uses an internal synthetic stage, UUID, predecessor
result and plan. No fixture is published to ROS. Actual ROS sensor and
clock observations, native Gazebo poses, controller state and the command
filesystem interface are used. One short outbound command is followed by
a replay of the same wire sequence ID. The fixture plan then expires and
the runtime stale-plan guard issues a brake. No trajectory is run to its
endpoint. The fixture is absent in the future non-stationary adapter path.

Native world poses are selected no later than the current ROS clock.
The adapter compares the time-matched odom TF, anchored at the original
spawn, with Gazebo world pose. Map poses and costmap origins are transformed
at the relevant message stamp. Freshness gates accept a current incremental
costmap observation even when the full topic snapshot is unchanged.
Causal attribution additionally uses read-only full GetCostmap snapshots,
whose rolling origins and timestamps are explicit. Raw full topics and
increments, clocks, scans, plans, action statuses and TF are archived.

The future action-client class in mission_events.py observes acceptance
and the matching goal result without changing the baseline client's goals
or execution. It is not constructed or run by the stationary launcher.
A planned path has no UUID field. The live adapter checks the active
action status, source stamp, mapped goal endpoint, and non-overlapping
acceptance before attaching the action UUID locally. A confirmed result
and zero error are required for predecessor success. Unused opportunities
are logged on stage completion or expiry. No obstacle poses are supplied
to Nav2 or SLAM.

For later causal review, raw ROS CDR records and native tracking are
preserved. The causal watcher saves the original remaining footprint,
matches timestamped scan rays to independently observed obstacle movement,
tests newly lethal world cells from stamped full costmaps, and compares
the later same-goal footprint with those cells. It logs subsequent
independent pose progress near the candidate alternative and the matching
action result. These checks nominate evidence for review. A stationary
fixture cannot establish a moved-robot outcome or causally attribute a replan.

Reported wall acknowledgement latency is the observed upper bound from
the adapter's monotonic request stamp to polling the controller's ack.
Simulation latency uses the ROS clock at the request and native tracking
and acknowledgement timestamps. Source clocks can differ slightly from
wall receipt order. The observed braking wall latency is the poll time
for the first BRAKING state seen; the physics trace establishes the first
actual velocity drop.

The active navigation UUID/result feed, plan association during autonomous
execution, actual obstacle-driven replanning and latency under moving-robot
load remain to be validated in a separately approved run. If the adapter
process dies, the accepted C++ supervisor still uses native Gazebo safety
observations; this phase does not validate a separate adapter-heartbeat
watchdog in that process.

The separate mission launcher can be inspected through its inert
`mission.sh --prepare-only EVIDENCE_DIRECTORY` mode. Its future execution
mode is gated by explicit authorization and startup checks. Before the
mission client can start, the supervisor verifies the controller and
baseline checksums, checks the mapped NavFn and DWB libraries, and runs
a 30-second stationary resource and scan preflight. The client reuses
Phase 15J's timed mission entry and records the accepted action UUID
and terminal action result in a separate journal.

The supervisor records VM and owned-process telemetry each second,
checks the adapter clock and scan heartbeat, and stops its owned process
groups on exit. The `launcher-stationary` evidence folder contains the
focused stationary checks, telemetry, runtime maps and cleanup results.
The full mission-mode preflight and real action event stream await live
validation.

For an active column 3 movement, a confirmed G2 success can bridge a
bounded, 0.30 simulation-second transition into G3. Each decision still
requires fresh common-frame observations and evaluation of the remaining
sweep. Missing context, an invalid transition or an expired bridge
requests braking. The bridge never initiates or rearms movement. The
handoff cases were verified with synthetic fixtures.
