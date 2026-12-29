# Signed train predictions

Use `oasis_control.train.bidirectional` for offline research. Keep the
[forward API](train-prediction.md), [assembly](train-components.md),
commissioned selection and protective limits independent. This library
cannot issue commands. A simulation result carries no operating authority.

## Reproduce a comparison

Run with NumPy and `oasis_control` on PYTHONPATH. Supply the immutable
profile bytes and expected file digest from the producer. For example,
the following flat, illustrative comparison uses signed applied volts and
an assumed incremental braking rate in inverse seconds.

```python
from oasis_control.train.bidirectional import (
    Segment, State, candidates, load_model, propagate, pulse
)
from oasis_control.train.rail_load import Road, Section

def compare(raw: bytes, sha256: str):
    tangent = Road(1., (Section(0., 0., 0.),))
    model = load_model(raw, sha256, tangent, brake_s_inv=1.)
    start = State(0., 0.)
    end = pulse(model, start, -3., .125)
    assert end.withdrawal == propagate(model, start, [
        Segment(.125, -3., "drive")
    ])
    return end, candidates(model, start, -.008, [(-3., .1), (-3., .125)])
```

Use `rail_load.four_contact()` on the bridge. Preserve the paired
`rail_load.axle_load` and survey for older two-contact partitions.
Keep nominal J0 rear chainage unwrapped.
Station stripe x increases in reverse. Map a pair of exposures with the
same registration draw. Keep competing transforms separate. Direction
changes leave offsets and axle identity fixed. Simulate a verified stop
as a new origin only when independent rest evidence supports it.

## Evidence and timing

A state is at its estimate epoch in m and m/s. Apply only the part of the
schedule after that epoch. Preserve exposure, receipt, decision, dispatch,
issue, firmware and electrical epochs. Use integer Station wall ns for
`Edge` and same-host monotonic differences for elapsed controller time.
`duration` returns the possible duration between paired firmware edges.
It does not measure electrical response or physical rest. Retain each
contiguous ordered timing sample, including its common clock errors.
For a future request add one sampled pre-application interval externally.
Never add it to confirmed history. Never refilter indicated inputs or
apply camera latency to a tracker query that has already propagated it.

Provide signed green-minus-blue volts, or set volts to zero and pass a
signed nonzero confirmed count for the effective voltage approximation.
The requested PWM, firmware value, loaded voltage and feeder RMS current
are separate observations. Count zero alone cannot identify polarity or
prove circuit continuity. Use `brake` for an intact powered bridge with
D5 low, `open` for disconnected traction and `gap` for lost contact.
Resolve ambiguous cases as separate scenarios. Braking here is an
aggregate incremental rate. An open-circuit passive coefficient fixed at
zero in a powered-only fit is an unidentified placeholder.

### Exposure support and replay

For one confirmed on/off pair, construct
`pulse_timing.PulseBrackets(start, stop)` from the two `Edge` records.
Use `support(first_ns, last_ns)` to distinguish definite from possible
interior exposures. Include exposure duration, row timing and clock
uncertainty where available. A timestamp alone only tests a point.
`corners()` enumerates unique firmware timing cases. They need not
bound the motion. Preserve the joint clock assumptions separately.

Each `AppliedPulse.replay` takes zero-length before, during and after
`Segment` templates and clips their intervals at the state and query
epochs. Split again for pickup changes. For a hypothetical future
request only, use `AppliedPulse.future(issue_ns, delay_ns, applied_ns)`.
The last argument is assumed energized time in ns. An issue-to-cutoff
target, tap response and first direct rest are separate observations.
See `oasis_control/test/test_pulse_timing.py` for both signs.

## Model compatibility and uncertainty

The loader accepts an original `oasis.offline.longitudinal/1` profile or
a JSON `oasis.train.bidirectional/1` object containing that `profile`,
`units` equal to SI, `commissioned` false and positive
`reverse_gain_scenario`. SHA-256 covers all original bytes. Preserve the
producer's parent, configuration and partition metadata. Check installed
identities, timing, survey and track separately before interpreting
results. The loader has no access to those installations.

Use one standard normal vector per experiment with dimension equal to
the covariance order, passing it as `draw` to the loader. Repeat the
whole schedule under each joint scenario. Reject nonphysical draws
explicitly. Retain censored results when no rest is reached by timeout.
Summarize endpoint and residual distributions separately. A scenario
range needs a justified sampling model before probability claims.
Never pool repeated frames as independent trials. A correction under
squared loss helps only when its expected reduction in squared residual
exceeds the additional variance and bias, including shared state error.

For independent motors pass a resolved physical `Consist` to `Dynamics`.
The common resistive supply uses signed rim speeds relative to polarity.
Applied measured voltage bypasses supply estimation. Pickup gaps attach
to motor sites. Aggregate reverse gain and low-speed excess are optional
sensitivity terms. Individual winding currents, temperature, coupler slack,
history and per-motor asymmetry need independent measurements.

Run `python -m pytest oasis_control/test/test_bidirectional.py
oasis_control/test/test_consist.py` for synthetic recovery, polarity,
timing, assembly, inverse and convergence cases.

## Matched recording of an attended local pulse

For an approved single commissioning pulse the Mac client can take an
absolute Unix socket path in `OASIS_TRAIN_PULSE_RECORDER`. Use an isolated
socket per trial. The preview supplies `max_s` from the complete route
budget for sizing the recorder. Keep the original digest, preview,
direction, generation and independent resident checks. Never infer applied
duration from this budget or the withdrawal target.

Start the Mac receiver before the console and run the installed
`record_v3` witness with that preview. It needs the per-topic first and
latest monotonic receipt times in `progress.json`, a unique survey,
publisher counts and an issue count. For pulses, require at least two
seconds of coverage on each live topic and on the relay. Both checks
require an advancing, flushed common payload. A missing or failed witness
can veto before submission or before the challenge reply. There is no
fallback to an unrecorded request.

Preserve all Mac gaps for causal replay. Only strictly increasing sequence
skips in the best-effort Mac v3 stream or its producer counter can be
included in `relay_check_required`, a subset of the issue count. Preserve
publisher changes, resets and other topic losses as separate issues.
Require consecutive relay events and reconcile every common payload and
the entire required window offline. The local socket cannot prove physical
rest, native coverage or electrical withdrawal. Keep both recorders and
the retained claim through terminal evidence and late deliveries. Check
the ticket and seal before releasing claims. Never automatically retry.
