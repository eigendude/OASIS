# Station approach and withdrawal replay

The offline controller uses two distinct epochs. An exposure contributes
to a decision only once its result reaches the controller. A forecast may
then propagate to a later expected electrical application. All three
epochs are integer ns on the same aligned clock. Keep command time,
discrete electrical confirmations and optical availability separate.

## Approach

Pass one ordered camera and calibration epoch to
`oasis_control.train.approach.estimate`. Split at missing identities,
registration changes, invalid detections or a clock reset. Keep gaps in
the time series. The estimator refuses stale data, duplicate exposures
and rank-deficient histories. The elapsed window retains the first
sample covering the requested physical duration. It never fills gaps by
interpolation. The minimum of five distinct exposures concerns this
quadratic experiment only. Rest, stop and commissioning gates are
independent.

For a motor reference, propagate only actuator evidence available by the
decision, using the same clock as the observations. Include separate
branches for incomplete pickup and unconfirmed transitions. Supply the
predicted reference position at each exposure and a residual covariance
at the forecast epoch. A reference derived from future confirmations,
later camera results or a smoothed trajectory would leak the outcome.
The returned covariance describes the specified conditional model.
Shared spatial offsets enter once. Carry scale, lens, clock, motor and
mechanical uncertainty across paired scenarios and retain any unbounded
terms separately.

## Terminal travel

`oasis_control.train.braking.predict` operates at electrical withdrawal on
a level tangent. Propagate any decision-to-withdrawal travel first.
Use `train.bidirectional.Edge` records to preserve the original transition
bounds. A release return timestamp may follow the actual change. Do not
use it as a pre-release lower bound. Keep the last powered scan, first
zero scan and subsequent continuous zero evidence distinct.

Supply correlated signed draws for one mode, direction and consist.
The baseline loss law has rolling resistance and linear damping. Voltage,
powered duration, incoming acceleration and reversal history influence
the withdrawal state. No independent post-cut memory coefficient is
assumed. Evaluate D5 zero and open circuit with separate parameters.
Unresolved pickup interrupts the assumed drive history. Keep that case
outside an uninterrupted terminal model. Preserve unsupported draws in
the denominator. Their flags test the supplied position and speed
envelope only.

These routines grant no motion permission. A correction still requires
an independent admission, whole-vehicle clearance, visibility, verified
post-zero rest and evidence for the new direction. Retain failed
commissioning and unverified endpoints outside fit and validation.
