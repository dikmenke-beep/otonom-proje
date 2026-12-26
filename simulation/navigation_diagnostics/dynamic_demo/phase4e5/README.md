# Phase 4E.5 artifacts

This isolated phase uses the existing controller and the Phase 4E.4 TF
pipeline. The diagnostic launcher accepts only the G1/G2 mode and
requires the offline gate. It freezes a single environment-only
registration from a coherent stationary window before the first goal.
No periodic registration or approved budget change is implemented.

analyze.py produces the matched trajectories, aggregate statistics and
plot. wheel_replay.py uses archived wheel-link TF to estimate covered
wheel travel. regression.py evaluates the frozen registration across all
available matched moving observations. validation.py audits the
diagnostic, and archive.py compresses its physics evidence losslessly.
The earlier evidence and accepted binaries are read-only inputs.

Simulation stopped before goal acceptance on the first diagnostic.
See the Phase 4E.5 evidence report.
