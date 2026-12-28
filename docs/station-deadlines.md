# Station decisions at recorded deadlines

Use the [optical history](optical-smoothing.md) and the
[signed model](train-bidirectional.md) offline. The deployed return
controller keeps its input freshness, handoff, stop and rest checks.
An estimated state does not establish sight, motion or electrical zero.

Prepare one immutable snapshot per decision, using only arrivals through
that deadline. Record owner consumption separately from tracker emission
and independent logger receipt. Insert v3 events in availability order,
replace an earlier provisional result by key and process retractions.
Discard unresolved gaps for acceptance. Retain the query epoch, preceding
exposure, last contributing exposure, registration epoch, conditional
position and velocity covariance and the common alignment uncertainty.
Keep the exact-only history for direct evidence.

Use `train.decision_replay.History` for complete aligned issue histories.
The initial template starts with an observed mode. Include every issued
change with the last old scan, issue, first confirming scan, receiver
time and a chosen application time within that bracket. Include every
pending issue even if its later confirmation misses the decision.
An unconfirmed final issue ends coverage before that issue. Split
histories on missing evidence. Never infer pickup from a drive count.
Compare timing cases with the same whole-run samples and common offsets.
The model receives only the overlap after the state epoch. Pass future
inputs explicitly, including any remaining drive before effective zero.
Never shift a confirmed transition by another dispatch or ADC delay.

For each available query compare the online snapshot with the earlier
state revised at the current deadline, and score both separately against
a retrospective reference. A lagged pose propagated freely to the
present omits information about intervening process disturbances. Given
the same observations, a linear Gaussian filter already has the current
conditional distribution. For a smoothed earlier state X, a later state
Y and transition F, the conditioned disturbance is W = Y − F X.
Its mean is generally nonzero, and Cov(X,W) = Cov(X,Y) − Cov(X) Fᵀ.
Include those cross terms to recover Cov(Y). Obtain Cov(X,Y) from the
ordered backward gains and the later smoothed covariance with the same
deadline. Never add the two estimates as independent measurements.

Treat nonlinear free propagation, changed associations and different
response models as paired experiments. Keep shared source errors,
withdrawals, censored rests and held-out requests. Require independent
endpoint evidence and a reviewed [Station release](station-return.md)
before changing live predictions or adding latency.
