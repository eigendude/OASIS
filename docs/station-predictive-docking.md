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

## Actuator replay and tap timing

Use `train.rail_replay.decode` on a complete joined Station rail snapshot.
It checks the ADC packet and uses the installed D4, D5 and Timer0
decoder, including digital endpoints with a retained compare value.
Preserve the command, the last old and first new readbacks and their
clock uncertainty. Keep bridge receipt distinct from availability at
the controller. A readback confirms a programmed setting at a scan.
It does not locate the exact electrical transition between scans.

For each possible transition history, `Step.average` supplies an ideal
signed bridge average or a specified transfer sensitivity. Use signed
counts from readback and a compatible supply observation. Model the
mechanics separately. Use `predict_taps` to compare the average with
the [voltage acquisition](station-traction.md#paired-voltage-scans).
Pass per-tap effective poles from the applicable experiment, with the
calibrated volts per code already including divider gain. Preserve
the original supplies, tap sums, clipping and floor flags, scatter,
apertures and calibration together. Vary common gain once per history.
The average envelope omits PWM ripple and unknown ground offsets.

Run only on the original readbacks available at each causal deadline.
Treat later scans as diagnostic evidence. Electrical zero, a zero
code, and independently verified rest are three different observations.
The offline replay leaves every protective threshold in effect.

## Stationary pulse comparison

`oasis_control.train.pulse_choice.compare` compares offline forecasts
against holding at the current position. Every option must contain the
same joint start and goal draws keyed by history and sample. Propagate
the same motor, calibration and electrical uncertainties across actions.
Record actual signed powered and coast travel separately. Include zero
displacement for a failed pickup. An unobserved outcome remains unresolved
and cannot be silently removed or scored as zero.

A caller selects the upper tail fraction, its weight relative to mean
absolute error, and a minimum improvement in metres. Evaluate each
possible history separately when the preceding loaded direction is
unknown. The smallest paired improvement controls selection. A caller
must establish support for the entire motion and recovery independently
before an option can be selected. These decisions and input distributions
remain external to the routine. A simulated selection confers no authority
to issue a command. Every correction needs a new verified resting state,
new forecasts and all normal admission checks.

## Prediction at the Station decision epoch

In offline replay, call `train.predictive_return.shadow` on a copy of the
return worker at its original first constant command. It uses the worker's
signed route, unwrapped rear goal and dock tolerance. The resident policy
and direct verification gates are unchanged. No model is commissioned.

One row represents one realization throughout. Keep the state, weight,
calibration, pickup mode, onset, physical rates, application and electrical
zero paired under one immutable lineage. Convert all clocks to aligned
integer ns before subtraction. For pending commands draw a possible
application from prior evidence. Tighten only after firmware delivery.
Project candidate withdrawal to electrical zero with the execution delay
included once. Never lengthen a pulse to resolve a missing observation.

An informed anchor covers the history through its state epoch. Carry the
active mode, absolute onset and parameter draws across that boundary.
Apply only the remaining interval. For delayed independent optical fixes,
evaluate the likelihood at exposure and carry the resulting weights forward.
Roll back for older fixes or revised input history. Retain the earlier
decision. Never supply overlapping estimates as independent fixes. Keep
process and registration uncertainty shared within each draw. Review
innovation, effective sample count, direction and support separately.

The constant-rate tangent model starts from rest or a compatible moving
state. Split at a change in command or contact. A post-zero anchor leaves
the original cut state unavailable and forecasts the remaining coast only.
A new correction requires direct rest and fresh qualification.

## Direct optical delivery

For a comparison with native luminance, preserve both raw measurement
reports. Join them on restart generation, sensor timestamp, sensor
sequence and calibration digest. Supply aligned exposure, buffer,
processing start and completion, supervisor and consumption timestamps
to `train.optical_arrival.innovations`. Historical decoded frames may
lack intermediate processing times. A missing consumption timestamp
cannot be replaced with detector completion. Use the first valid
consumed representation once. Pass the set of already assimilated
identities from the distributed estimate. Rebuild from an earlier anchor
when necessary. Keep shared calibration out of independent sensor noise.

The C++17 shadow interface in `oasis_control/native/predictive_return.hpp`
evaluates up to 64 joint scenarios, eight resolved edges per scenario and
eight ordered corrections. Each input snapshot belongs to one camera,
registration and clock epoch. Resolve PWM, pre-sensor voltage, application
and electrical withdrawal in the caller, including alternate pickup and
contact hypotheses. Use absolute readiness times even across a split.
The last edge must be electrical zero. Form posteriors with the same
conditional likelihood as the Python controller. Numerical output is a
research estimate only. The caller owns deadline checks, raw evidence,
joint support and calibration. Run off the supervisor path and ignore
late or invalid results. Withdrawal never waits for a prediction.

Build the standalone test with a C++17 compiler and assertions enabled.
It exercises consumption, mismatched epochs, duplicate exposures and
bounded counts. It also reads resolved transitions on standard input for
comparison with `train.motor_replay`. No C++ service or device is started.

### Multiple cameras at one return deadline

The offline `train.multicamera_return` adapter accepts the estimator's
`Contact` with the original payload digest and a Station consumption stamp.
Use distinct channel names for Hallway color and registered depth. Pair
native and encoded copies by the original channel, generation, sensor
stamp and sequence. Never infer that join from the nearest timestamps.
Pin the calibration and registration applicable to each exposure as known
at this deadline. Rebuild the window on every revision. Missing parents,
forks, retractions and unsupported contacts suppress that exposure. Compare
early and exact windows separately. Keep original rejected records too.

Start each replay from a common earlier joint state. A centralized state
must have arrived, been consumed, and identify its assimilated revisions
and electrical watermark. Rewind if any of those revisions change. Project
the same electrical scenarios at each selected exposure, then condition
current state, withdrawal and rest together. Pass correlated errors already
represented in those scenarios as paired unit draws. Marginalize other
common effects once by signed loading, including T0, lens, registration
and any projected timing error. An unresolved systematic stays unresolved.
The joint Gaussian comparison assumes independent residuals after these
terms. Check innovations and effective support before interpreting it.

This is a replay calculation outside supervision. Camera silence, clock
gaps and association loss confer no permission to move. Preserve independent
local evidence, admission, heartbeat and withdrawal on their existing paths.

For characterized timing use the matching `measurement.async_contacts`
exposure, including clock pivot, row, drift, independent jitter and shared
clock factors. The replay averages position over the integration window
with Simpson quadrature. The mean endpoint difference divided by exposure
duration linearizes a timing shift about the prior. Repeated factor names
combine with their signs before marginalization. Keep unresolved aperture
and clock corrections outside the point-sampled comparison. A window
crossing the anchor or detector completion has no supported prediction.

### Price the next observation before deciding to wait

The offline `train.optimal_return` solver accepts an already screened
matrix of alternatives. Each row keeps an entire joint realization of
the vehicle, observations and command path together. Column zero requests
withdrawal now. Later columns are the remaining permitted opportunities.
Callers precompute a new terminal trajectory for each changed release.
Use loss in the desired units and normalize positive sample masses.

For a single future report, give the channel probabilities conditional on
each world. Include an explicit missing-report column. Weight each future
loss by the joint probability of that world and outcome, minimize over
future actions separately per outcome and sum. Compare this continuation
risk with the risk of withdrawing now. The best fixed future action less
the continuation risk gives sample information value after deferral.
Perfect information at the current decision can also change whether to
wait. With a single remaining future action the next observation can
reduce uncertainty without changing the action. Charge the loss of giving
up the current option separately. Never add marginal values for dependent
sensors.

For a finite horizon, use `solve` with a nested partition built solely
from observations consumed by each deadline. Child labels must represent
the full observed history. Use disjoint draws for policy evaluation.
`Schedule` is an inert monotonic deadline model. A proposed earlier
deadline can be accepted only once available. Independent protection
always preempts it, and a fired schedule remains terminal. This module
has no timer thread, ROS dependencies, authority, or path to traction.
Existing admission, dispatch, heartbeat, in-motion evidence, protection,
operator stops and firmware watchdog remain independent.
