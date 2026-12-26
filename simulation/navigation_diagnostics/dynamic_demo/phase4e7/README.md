# Phase 4E.7 offline audit

`replay.py` reads the Phase 4E.6 trace and indexed CDR archive and
compares odometry and odom-to-base TF callbacks at identical simulation
stamps. It exercises the accepted bracket, heartbeat and outage rules.
It never launches a simulator or modifies a prior artifact. This
directory contains no runtime changes. See the evidence report for the
approval boundary.
