# Passive bridge measurement

This procedure describes the archived Precision detector. The current
[optical tracker](boxcar.md#optical-boxcar-measurements) runs on MegaPegasus.

Set the train_observer parameter independent_bridge to true to replace
hinted Falcon confirmation with registered end markings. Use a separate
process name, remap both observation and optical_pose outputs to private
topics and set evidence_path to a new file for diagnostics. Individual
detections in the sidecar remain available without agreement. A current
Station match can [update the track alone](boxcar.md) within its local
search window. Check the selected sources and weights before counting
a second observation. Hallway and Falcon each need another view.

The initial search covers J1 ±448 mm. Use a four-millimetre grid and
allow up to three pixels of horizontal registration residual. After a
confirmed observation the radius grows by 650 mm per elapsed second
plus 20 mm. After 850 ms reacquire across the supported bridge search
region. A missing registration, weak or competing response or edge
maximum is a gap. Flow needs two confirmed registrations less than
250 ms apart. Side panel hints outside this region have no independent
standing. Hallway rejects impossible jumps from the last accepted fix
within the same continuity interval.

The mask excludes old corroboration. Inspect the sidecar weights for
individual velocity sources. Independent bridge mode uses scalar
covariance intersection with equal information shares per measured
axis. Shared geometry, unknown clock offsets and systematic alignment
errors remain separate. A detector scale alone is not an empirical
standard deviation. The tracker and renderer may extrapolate. Neither
their predictions nor this observer supply train control.
