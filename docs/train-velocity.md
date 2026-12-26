# Forward velocity recommendations

The reusable [velocity package](../oasis_control/oasis_control/train/velocity)
returns one proposed integer count. It has no hardware, ROS, scheduling or
admission interface. It does not implement parking. See
[forward prediction](train-prediction.md) for the powered force convention
and [T0](coordinates.md) for building a periodic axle load table.

## API version 1

Parse a verified longitudinal/1 profile with `model.Profile.parse(row)`.
Check the revision, equipment, training split, voltage range and calibration
externally. Construct its `plant(road, step_s)` once per episode. In a
powered-only profile the powered coefficient already includes passive
linear loss. A separated profile adds both terms. A manually constructed
Plant may instead contain several motors. Supply a matching joint
acceleration uncertainty function for robust control.

Use a single joined integer nanosecond timeline. Pass an upstream optical
posterior, with original camera and exposure identity, receipt time,
registration generation, revision sequence, unwrapped State and conditional
(Pss, Psv, Pvv) to `observer.Fix`. Retain the registration allowance in
metres. Use `Observer.update` in delivery order. A correction supersedes
the same key, with None for retraction. Supply recomputed downstream
posteriors after tracker rewind. The observer selects one latest state
without treating correlated posterior reports as independent sightings.
Use the original exposure, never a query time or a future-smoothed state.
A new calibration generation invalidates old history. Reset on clock
rewind, relocation, trial start or model change.

At an eligible decision, call `predict(plant, now, application, history,
hold)` with complete half-open confirmed Interval values through now.
Use the actual timer count and measured mean rail volts when available.
Never infer an edge from the command alone. Retain both scan brackets,
clock uncertainty and missing intervals in the journal. Propagation uses
the existing Scenario dynamics followed by an explicitly assumed hold.
Conditional covariance uses a local constant velocity transition and one
acceleration perturbation over the whole age. Grade discontinuities,
edge uncertainty and common timing errors require additional scenarios.
An upstream application-time posterior may supply Forecast directly.

Construct `control.Policy` from independently allowed counts, minimum
dwell in seconds, empirical speed and PWM knots, fixed baseline, gains,
move penalty and risk multiplier. Use one `Controller(mode, plant, policy,
profile.acceleration_sd)` per trial. Call `update(forecast, current,
reference, origin_ns=start)` once per eligible decision. Reference takes
elapsed seconds and unwrapped rear metres and returns positive m/s.
Use `reset()` before reuse. Treat Unsupported or invalid data as no
recommendation. The caller owns saturation limits, eligibility,
confirmation, dwell, missed deadlines, loss handling and all protection.

Fixed and lookup are open-loop comparators. PI uses a clamped empirical
inverse. Force uses the existing midpoint inverse. Both add proportional
correction and bounded conditional integration. MPC enumerates all
permitted first counts with a quantized least-squares continuation.
Robust mode additionally scores coherent upper and lower perturbations
of state, parameters and spatial load. These are stress scenarios without
a coverage guarantee. Integral trim estimates slowly changing effective
load in counts. Integration freezes on provisional states and outward
saturation. Reset clears all trim and decision timestamps.

A future attended `train.sh drive --speed 0.5 --attended` belongs to
the resident integration owner. This library neither registers that
command nor changes any installed limit. Log every input, decision,
rejection, timing and readback to permit causal replay. A different
recommendation requires a newly simulated trajectory.

## Resident adapter

Use `adapter.Adapter(controller, max_age_s, max_sigma_m_s, max_step)`
for a constant requested speed. The caller supplies age and conditional
sigma limits and the maximum count change allowed on that decision.
`update(forecast, current, reference_m_s)` returns Decision with
application speed and conditional scale, saturation including slew,
terms in counts and the post-decision replay tuple. A slew limit also
freezes trim. Check valid before reading pwm. Pass None on lost support.
Restore a saved tuple only with the same clock, model and configuration.
The adapter proposes a count only. An independent owner must determine
whether it can be applied. Record proposals and actual inputs separately.

## Timing contract extension 2

A tracker query already propagated to a later epoch must specify
`Fix(..., state_ns=query_ns)`. Pass captured exposure and actual joined
receipt separately. Use `observer.propagate(plant, fix, now, application,
history, hold, max_age_s=budget, acceleration_sd=scale)`. For exposure
0, state 100, receipt 160, decision 170 and expected application 200 ms,
the function advances 70 ms of confirmed input and 30 ms of assumed hold.
It reports observation ages 170 and 200 ms, with 100 ms of propagation.
The full observation age determines freshness. A common time origin shift
cancels. Vary cross-host offsets once per host in a sensitivity replay.

Use `epochs.timeline` with the confirmed level before the supplied
changes and ordered nonoverlapping brackets. Keep both scan bounds and
the confirmation receipt. No requested count or future scan establishes
past history. A known change has equal endpoints. Repeat with fractions
zero and one to assess edge sensitivity. Those scenarios do not bound
all possible nonlinear responses. Reject missing support separately.
No dispatch latency applies to these historical edges.

Charge predicted transport only to the next request. Use calibrated PWM
equivalents for unknown future volts. Use a measured rail mean directly
over its supported interval. Keep the acquisition window and filtering
separate from actuator lag. Only a model specifying an external
first-order electrical response can use `epochs.rail_mean` with explicit
mode enabled. Unidentified response supplies no extra time constant.
The existing longitudinal law already integrates inertia and damping.
Do not add a second motor lag. Profile replacement requires a new
episode and an external check of epoch, geometry and equipment identity.
See the executable [timing vectors](../oasis_control/test/test_velocity.py).

## Assembled plants

Use [the component registry](train-components.md) to verify the complete
assembly before constructing a controller. Pin a separate calibration,
allowed count set, observer configuration and validation record to that
assembly. A profile for a combined effective plant never supplies the
missing characteristics of another motor. Reject a passive or locally
non-forward combination. For synthetic tests, a shared count feeds the
entire consist. The force inverse evaluates the full acceleration law.
MPC uses the assembly's acceleration at low, high and mid-duty at every
preview cell to include different axle locations, contact loss, supply
sag and opposing drives. This local secant is an approximation. Validate
the approximation at the requested operating point. Robust prediction
requires an uncertainty function calibrated for this composition.

Use `response.linearize(plant, state, low, high).gains(kp, ki)` to turn
chosen acceleration feedback rates in 1/s and 1/s² into count gains
using local acceleration per count. A near-zero forward sensitivity can
produce large gains. Check authority and saturation over the full route,
including split grades, before adopting a schedule. Never infer an
equipment limit or a validated calibration from motor count.

### Experimental descent preview

For offline comparison, construct `velocity.envelope.Preview` using the
same four arguments as `Adapter` and the keyword arguments
`visit_s=0.45, visits=3, margin_m_s=0.020`. This uses a separate, private
controller instance. Each forecast tests the proposed input followed by
the fastest allowed powered decrements. If the nominal prediction crosses
the reference plus the margin, a bounded bisection searches for a lower
first count. Outward trim freezes behind the limit. The approach may slow
too early. An infeasible result still contains a bounded recommendation
marked `preview exceeded`. Neither success nor failure establishes a speed
bound. No passive model, reliable future change time or actuator permission
can be inferred. Recheck peak and minimum speed over complete laps.

The preview assumes locally monotone forward speed response over a dense
integer count range. Quantization, changing track loads, supply sag and
wheel contact can violate that approximation. A call adds at most ten
short rollouts of eight samples per visit, for up to four visits. Measure
timing on the intended equipment before considering integration. The
installed adapter and its defaults are unaffected.

## Forward positioning in simulation

Use `velocity.positioning.Window` with unwrapped T0 rear-contact metres,
an ordered interval and SI speed, acceleration and history requirements.
Lift the entire interval with `ahead` before comparing distances. Keep a
crossing interval continuous across J0. A caller can score several upcoming
windows from the same state. The experimental designer selects the request.

For each projected command transition pass `onset` a decision-time
`Forecast`, a confirmed input and a prospective application-delay bracket.
The three samples check kinematics, including the previous input through the
transition. Derive margins from the posterior, common registration error
and model uncertainty. Check continuous support and the resident envelope
separately. Sampling neither bounds extrema nor establishes probability.
Never propagate an already projected state over the future bracket again.

For a standing start independently observe rest and electrical zero.
Recheck after the entire coast before considering another request.
`allocate_damping` tests alternative unpowered behaviour on the unsplit
single effective motor. The powered trajectory alone cannot determine this
allocation. These helpers cannot authorize an experiment, clear a stop or
resume motion. The separate resident positioning module owns wire limits
and execution checks.
