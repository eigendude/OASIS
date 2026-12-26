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
