# SLAM lifecycle readiness

Phase 4E.12 SLAM Toolbox reported that its get_state response could not
be delivered. This preceded its later configuration and activation.
Advancing populated maps in the archived ROS index confirm that SLAM
subsequently ran. The adapter only retried a completed inactive future,
so the missing response left the required state pending indefinitely.

Phase 15J uses map traffic, sensor and transform readiness, a bounded
navigator lifecycle wait and simulation warmup. Phase 4E.13 keeps the
stricter Phase 4E.12 requirement for fresh active replies from SLAM,
Nav2, both costmaps and Collision Monitor. One request per service is
allowed at a time. A 400 ms timeout removes the pending request and
cancels its future. Re-query is bounded and late replies cannot update
health. The 75-second overall startup timeout is unchanged. The gate
also verifies that a populated live map advances in simulation time.
