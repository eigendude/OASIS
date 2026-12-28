# Offline longitudinal prediction

The train modules in `oasis_control` have no writer, ROS callbacks, device
connection or admission authority. The resident owns all physical decisions,
admission, actual route expansion, cancellation, watchdogs and withdrawal.
A simulation can propose counts. A closed-loop simulation does not make the
resident a streaming controller.

## State and forces

Supply unwrapped rear contact chainage in metres from J0 and forward speed
in m/s. The plant is forward only. A backward relocation starts a new state.
Split propagation at every confirmed input change and retain both ends of
each actuation bracket. Use the exposure epoch for the state, the receipt
epoch for availability and the expected application epoch for prediction.
Subtract integer stamps before converting intervals to seconds.

For Motor 01 on the [Station bridge](coordinates.md), use
`rail_load.four_contact()`. Evaluate sine of grade and absolute
curvature at 0, 48, 124 and 148 mm ahead of the rear on nominal
chainage. Recompute at all 312 periodic wheel crossings. Equal static
shares assume no load transfer. The 160 mm chord determines tracking
pitch. Use `rail_load.axle_load` with the original chord and quadrature
when reproducing historical two-contact assemblies.
Each axle samples its own rigid piece. Nominal piece length and surveyed
rail rise give grade. The absolute signed turn divided by the nominal span
gives bend magnitude. Keep seam losses zero unless independently supported.
Bank, load transfer and longitudinal slip remain unmodelled. Rebuild the
table after a track change and check the grade and contact registration.
No motor coefficient encodes a joint number.

`longitudinal.Plant` integrates position and speed with midpoint forces.
Use a step short enough to resolve seams at peak speed. Check convergence
by halving it. Off removes the powered force. A pickup factor of zero
interrupts that motor. Use a new input to represent recovery. In this
effective law an energized motor contributes gain times mean rail voltage
minus damping times speed, scaled by pickup. If voltage is unavailable,
use count times the effective full-scale voltage divided by 255. This law
approximates back EMF, brush loss and electrical loading together. It does
not use feeder current. Shared rail voltage cannot identify separate motor
gains in a fixed consist.

Rolling, linear, quadratic, curve and seam resistance oppose forward motion.
Weight along the grade uses translating mass. Inertia includes the additional
reflected mass. Static resistance exceeds rolling by the specified breakaway
increment. The first zero crossing clamps speed. `coast` returns an unwrapped
rest position or a censored result at timeout. Without a mass measurement,
normalize effective mass to one and scale **all** forces, translating mass
and reflected mass consistently. Report the resulting coefficients per
effective mass. Avoid interpreting them as measured thrust.

## Prediction

Build a `prediction.Scenario` from the optical state and an ordered history
of inputs covering observation age plus application lag. Never fill a missing
interval silently. For uncertainty, sample the full joint state and parameter
covariance and carry each common calibration or timing shift once through a
scenario. `stops` keeps censored draws. Report their count with the supported
quantiles. Neither an empirical quantile nor an estimated rest authorizes
a physical stop declaration.

Supply an allowed set of forward counts, dwell, position-dependent speed,
rates of planned speed change, feedback rate and optional unwrapped goal to
`Plan`. Call `choose` at visit boundaries. Both variants use the same delay
prediction and compare immediate coast with one more minimum visit. The
feedback variant inverts the force law at planned speed. Predictive mode
also compares two-visit rollouts and searches discrete terminal neighbors
where a goal is bracketed. Speed ramp settings shape the reference and
are not hard limits on acceleration. Zero ends the proposed sequence.

For a fixed offline trace, encode its positive visits as timed steps using
[trajectory](../oasis_control/oasis_control/train/trajectory.py). Check
`decode(encode(spec)) == expand(spec)`. Dwell, terminal coast or automatic
parking, direct Station gates, automatic departure and return visits,
exposure budgets and installed limits belong to the resident. Replaying
a sequence from simulation cannot reproduce feedback on a different
trajectory. Commissioning requires separate review and authorization.
