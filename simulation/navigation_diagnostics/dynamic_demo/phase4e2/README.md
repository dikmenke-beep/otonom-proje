# Phase 4E.2

The local Gazebo coordinator derives from the accepted Phase 4D source and
adds an optional-operation gate for this phase's adapter lease. The accepted
Phase 4D library remains in its original location and is checksum-verified.
The local coordinator accepts a lease up to 200 ms old on both the monotonic
wall clock and simulation clock, with 15 ms simulation clock lead tolerance.
The Phase 4E.1 adapter loop renews the lease every 40 ms when it has a valid
unpaused common-frame snapshot. Gazebo evaluates expiry inside its physics
update. Expiry clears permission to start and brakes a moving cylinder using
the accepted braking law. It cannot restart a held or failed cylinder.
The native swept-volume envelopes and controller configuration are retained.

The stationary heartbeat fixture suspends the running adapter after the
column 3 cylinder reaches cruise speed. It leaves Gazebo running to measure
native braking and then sends a test-only outbound request to verify expiry
rejection. It kills the suspended adapter and verifies process-group cleanup.
This fixture sends no navigation action. The live run uses a separate
evidence directory and checks the fault fixture before enabling its preflight.

The live supervisor watches process exits, unexpected physics contacts,
adapter/clock/scan heartbeat, common-frame context freshness, controller
failure and VM resources. On exit it signals mission, navigation and adapter
groups and leaves Gazebo up briefly to allow active-cylinder braking before
tearing down the remaining stack. Baseline checksums and the approved
controller checksums are recorded before startup and again after shutdown.

The accepted adapter records ROS CDR messages and an index with simulation
source and monotonic receipt times, native poses, action UUIDs, and candidate
causality events. The summary uses the physics pose log for robot travel,
separation and passage width and retains the per-cylinder event history.
