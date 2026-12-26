# Phase 4E.13 readiness recovery

The Phase 4E.12 adapter left its first SLAM get_state future pending
after SLAM Toolbox reported it could not send the response. The same
SLAM process then configured, activated and published advancing maps.
Phase 15J uses delivered map, scan, odometry, clock and TF observations,
a Nav2 active lifecycle reply and a simulation warmup for its static
mission. Phase 4E.13 additionally requires each lifecycle status,
including SLAM, from a successful current response.

LifecycleQueries maintains one request per node, expires an unanswered
request after 400 wall ms, removes it from the client, cancels its
future, and allows a controlled re-query. A retired future cannot
establish active state. A successful reply expires under the existing
500 ms health test. Startup retains the 75-second deadline and also
requires an advancing populated map, causal TF, native context and the
existing live sensor and costmap checks. The same polling code runs
after readiness.

No native source or binary was changed. The launch modes are the
dispatch-inhibited stationary and G1/G2 checks from Phase 4E.12.
