# Phase 4E.3 runtime corrections

The Phase 4E.3 adapter, trigger policy, handoff and stack are isolated
copies with targeted corrections. They use the accepted Phase 4E.2
Gazebo coordinator binary directly. The native watchdog and physical
envelopes are unchanged. Phase 4E.3 did not repeat the fault injection
or the accepted physical validation.

The shared speed check admits at most 2e-10 m/s above the configured
0.10 m/s for simulator arithmetic roundoff. The replayed cruise residual
was at most about 1.16e-10 m/s outside three separate measurable overspeed
samples. The stopping calculation still uses exactly 0.10 m/s.

The adapter carries distinct source simulation timestamps and monotonic
wall receipt and validation timestamps. A repeated source timestamp or
an invalid frame cannot refresh the last-valid record. The supervisor
uses the validation timestamp for the unchanged 500 ms wall watchdog.
The adapter selects a bounded causal controller sample and requests both
TF edges at an explicit bounded source timestamp. Queries continue to
fail closed on missing data, extrapolation or pose disagreement.

`regression.py` uses the original Phase 4E.2 logs without modifying them.
The TF replay uses recorded receipt order and source stamps with a
synthetic pose/odometry timing probe around the abort; it is not an exact
replay of executor scheduling. The live retry exposed ordering differences
between the separate TF journal and buffer callbacks. The frame-alignment
reconstruction compares the archived transforms to Gazebo at equal and
unequal source timestamps.

During this run physics observation and logging rates were unchanged.
The new run's high-volume CSVs were compressed after the audit and checked
byte-for-byte by decompressed SHA-256. Previous evidence was not changed.
To rerun `audit_run.py` independently, expand the compressed CSVs into a
copy of the evidence folder first.

The retry stopped during G1. See the evidence report. No further mission
or GUI run was made.
