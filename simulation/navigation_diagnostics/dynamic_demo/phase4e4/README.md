# Phase 4E.4 coherent frame validation

Phase 4E.3 used an ordinary adapter subscription to record /tf and update
the edge timestamp table, and ROS TransformListener independently
subscribed to the same topic to populate tf2. The listener uses a
reentrant callback group but has no dedicated spin thread in this stack.
A reentrant group does not order the two independent callbacks.
The executor serviced them on different iterations. Phase 4E.3 recorded
a received odometry transform at 21.380 s while the listener buffer was
only at 21.280 s. The queues also had different QoS and depths. Those
differences can affect delivery, but the observed ordering does not
establish which source of scheduling delay dominated.

The Phase 4E.4 adapter owns one subscription per TF topic. It inserts
valid transforms synchronously into tf2, then advances its availability
metadata in the same callback. It uses volatile dynamic QoS and
transient-local static QoS, both with the listener's original depth 100
and reliable delivery. Repeated stamps and static duplicates do not
extend freshness. Invalid, contradictory and out-of-order writes are
rejected. The executor neither waits for another callback nor uses a
latest-transform fallback.

The adapter uses the minimum of current causal Gazebo pose, odometry,
and inserted TF edge times as its explicit lookup timestamp. The
consistency check interpolates the Gazebo translation and shortest-arc
yaw inside a fresh, causal native bracket no wider than 50 ms. Both
observations must support the selected time. The existing 100 ms
simulation observation-age bound, 25 mm and 0.035 rad consistency bounds,
and 500 ms monotonic freshness watchdog still apply. Latest causal Gazebo
position is still used for environment-side safety rather than the
historical position used for consistency validation. The journal logs
both clocks, ages, bracket, disagreement, TF insertion and loop timing,
and the last advancing validation. The native lease is only renewed
after a fresh unpaused validation within the same speed budget.

The diagnostic selects G1 and G2 from the protected mission goal list and
keeps the original online navigation stack. It does not publish an
obstacle command or a native outbound lease. The separate full-run mode
requires a recorded passing diagnostic gate as well as offline replay.
Phase 15J's ROS archive has TF, scan, plan and map data, but lacks native
timestamped robot poses for this full comparison. Archived Phase 4E.2
and 4E.3 raw ROS and physics traces are used instead. Their physics source
ticks are available, but per-tick native transport receipt is incomplete,
so replay cannot independently prove live absolute availability.
