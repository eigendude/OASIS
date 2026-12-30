# Station measurement contracts

Estimate a contribution once, where its evidence exists. Preserve source
time, support, units, provenance and quality as far as the decision and
the recorded result. Keep the calibration and its underlying observations
separate. Report an SD, prediction SD or standard error as ±1σ only when
the statistic and its assumptions are identified. Archive deterministic
bounds and unknown systematic terms separately. The operation consuming
a measurement decides how much evidence it needs.

## Version 3

The Station conductor publishes a best-effort String on
`/oasis/train_measurements/v3` from its input timer. Require version 3,
model `station-01-joint-v3` and `irms` equal to `ACS37800-IRMS-uQ16/3`.
Feeder rows carry this tag independently. The owner retains epoch_ns,
sequence and verified_scan on joined reports. A scan and a timestamp
must correspond one to one across the raw and filtered join window.
Each bounded batch contains new electrical rows. A camera consumer can
add Station optical rows at the same source timestamps.
Discard incomplete intervals on overflow, conflict, gap or loss. A row
can invalidate an earlier stamp. Use integer ns and the kind as keys.
Relative ages use the Station wall clock and its recorded monotonic
offset. Match original publications and owner receipts independently.
An absent row, null, invalid quality or a late row cannot renew evidence.
Legacy messages and old trace fields retain their original meaning.

The underlying AnalogReadings, rail_scan, RailUncertainty, both PowerMeterV3
streams and original camera exposures remain necessary for reconstruction.
Raw and filtered PowerMeterV3 variance fields of zero
mean unknown. On Station the [ACS37800](../oasis_drivers_cpp/ACS37800.md)
supplies RMS voltage and current and signed active power. Neither RMS
field reports polarity. Preserve the [wiring configuration](station-traction.md#interpreting-open-feeder-readings)
with each comparison. The existing rail topic retains typical and observed terms.
The Motor HUD shows sample SD as ±1σ. Repeated codes give `±0 mV`.
Absolute accuracy remains unknown.

| Kind | Values, in order | Sample covariance pairs |
|---|---|---|
| uno | blue V, green V, unsuppressed green minus blue V, supply V, ratio V/V, bandgap code | blue and green, rail and supply, supply and bandgap |
| raw, filtered | Station and far V RMS, Station and far A RMS, Station and far signed W, sum W, sum A RMS | corresponding voltage, current and power pairs |
| station | fitted rear m to the right, its derivative m/s, second derivative m/s² | full 3 by 3 row-major covariance conditional on the quadratic fit |

For electrical rows, sample_sd follows that order. n and since_ns describe
the consecutive same-setting reports, at most one nominal second.
Covariances use half the variance of the sum minus half the two marginal
variances. The transformation before dispersion preserves shared terms
including AVCC and simultaneous load variation. The SD includes physical
variation. Neither the SD nor SD divided by square root of n establishes
accuracy. Persistent calibration, drift and wiring errors remain unresolved.

The Uno row joins both halves exactly. Use the raw sums and scales for
each tap. lsb_v is the nominal code step for A3, A4 and A0. Ten retained
codes follow a discarded conversion on each tap. A 0.1-code mean grid
does not establish ten independent observations. The two aperture spans,
separation and age are in µs. A3 precedes A4. Use each span and its start
to bracket a change. See [wiring](station-traction.md) for the RC poles,
PWM phase limitations, divider history and independent launch strata.
A floor flag means possible censoring even on the inactive tap. Saturated
taps are rejected. No negative headroom can be inferred. The bandgap is
a relative reference diagnostic. A0 clipping removes support. A1 and
helipad A2 cannot calibrate the rails. Without a reference, sag_v and residual_v are null.
Sag is open reference minus indicated
voltage. Residual is indicated minus loaded center. Their conditional SD
at fixed reference is the rail SD. Reference uncertainty and configuration
mismatch remain separate. Neither contrast establishes engagement.

For [ACS37800](../oasis_drivers_cpp/ACS37800.md) each VRMS code is
1.19 × 0.250 × (2008200/8200) / 65536 V. Each IRMS code is
1.19 × 30 / 65536 A. Signed PACTIVE remains
1.42 × 30 × 0.250 × (2008200/8200) / 32768 W per code.
At N=1023 nominal integration lasts 31.969 ms. The shared host stamp starts
sequential mux reads. Per-branch pub_ns bounds delivery from above, without
identifying chip phase. first_report_ns spans one or three report stamps
where available. Adjacent filtered samples normally share two reports.
Verify against raw values before use. Indicated energy integrates the
joint signed watts once. Keep timing, offset sensitivity proportional to
elapsed time and missing intervals separate. Neither branch establishes
winding current, motion or regeneration.

Station optical rows use five direct exposures up to 200 ms apart within
the causal history. The endpoint fit gives conditional covariance from
two residual degrees of freedom. Adjacent fits reuse four observations.
A missed association, duplicate or stale exposure breaks support. Keep
unresolved registration, spatial bias and clock offset separate. No use
of fit forecasts as measured crossings. Remote camera fixes and their correlation-aware combination
remain diagnostic. Read the position and velocity weights and original
exposure stamps in the fusion trace. A reused view can corroborate
association with zero new weight. Preserve disagreement with Hallway.
Do not interpret a zero off-diagonal placeholder as measured independence.

## Passive crossings

Use `measurement.crossing.crossing` on successive direct fixes in source
seconds and signed rear offsets in mm relative to one plane. Preserve the
two exposures. The reported radius combines the 2 mm registration band
and the empirical curvature allowance at the measured secant speed.
It is not a standard deviation. A partial exit feature can corroborate
travel but cannot substitute for a direct fix. Timing requirements and
lap eligibility belong to the consumer.

## Direct camera recording

Keep the original uncompressed detector input separate from the video
and the estimates derived from either path. Existing H.264 and CameraInfo
records can support decoded replay only. A legacy stream retains its own
identity even when a second stream has an identical exposure stamp.

Use the [offline tape checks](../oasis_control/oasis_control/measurement/direct_tape.py)
on an independently closed recording. Supply the declared endpoints,
loss count, camera generation, sensor sequence, sensor time, original
mapped header, calibration, effective configuration and detector identity.
Keep raw producer metadata and the file index under the acquisition
manifest. Verify that manifest before adapting the original rows. Follow
the producer's plane offsets and strides, including padding. For I420
retain original Y, U and V with their colour matrix and range. Luma alone
supports reproduction only if every required stage uses luma alone.
If a recorder repacks rows, keep the original layout and the packing map.

Stream the exact stored frame bytes and their independently sealed SHA-256
receipts through Closure.verify. Hash and replay offline. Keep the original
sensor times, exposure support, clock mapping and its error separately
from monotonic buffer availability, detection, supervisor receipt and
consumption. Associate actual uses with the corresponding decision,
electrical history and command. Receipt alone establishes no use.
Keep unused, rejected, ambiguous and missed observations, original
candidate identities and pixels, reasons, T0 contact, conditional
uncertainty and common calibration terms. Retain interrupted and
incomplete records with their losses even when verification fails.

Pair video only through a producer-supplied exposure mapping. Sequence
numbers on an encoded topic identify publications. The sensor sequence
can differ. Report unmatched frames on each path. Compare signed
differences only on matched direct contacts in the same coordinate frame.
Keep estimator revisions, predictions and retrospective fits separate.
The archive checks do not evaluate detector accuracy, prove rest or
authorize any command.

## Historical current evidence

Keep original recordings, policy receipts and research results immutable.
Use the release, type, topic and profile to identify the source scale.
Only the retired doubled indication needs the offline transform below.
Preserve unknown scale as unknown. Previously corrected indications and
independent physical specifications keep their own units. Never feed
historical rows to the owner. Require contract 3 and the matching profile.

| Quantity | Earlier doubled IRMS path | Contract 3 |
| --- | --- | --- |
| 30 A IRMS per count, A | 35.7 / 32768 | 35.7 / 65536 |
| Raw, mean, sum and current SD in A | x | x / 2 |
| Three-report current consistency tolerance | 1 × 10⁻⁹ A | 5 × 10⁻¹⁰ A |
| Acoustic report current | y mA | y / 2 mA, still 1000 mA per A |
| Motor 01 raw and filtered branch stop | ≥ 0.350 A | ≥ 0.175 A |
| Motor 01 mean of 15 raw sums | ≥ 0.350 A | ≥ 0.175 A |
| First raw branch trip | 322 | 322 |
| Current integral in A·s and absolute-voltage × IRMS proxy in VA | x | x / 2 |
| Current variance, current-current covariance in A² and I²t in A²·s | x | x / 4 |
| Covariance with one scaled axis | x | x / 2 |
| Relative current share with matched support | a / (a + b) | unchanged |
| VCODES, ICODES, VRMS, PACTIVE, integrated signed active energy | native units | unchanged |
| Signed power stop, branch voltage, hardware alarm | −0.150 W, 12 V, live fault | unchanged |

For a joint covariance apply D C Dᵀ with 0.5 on each affected current
axis and 1 elsewhere. Unknown variances stay unknown. The display proxy
uses `traction_power/v3`. Never substitute it for signed active watts.
Recompute nonlinear derived statistics and idle gates from compatible
inputs. DC reversal evidence at low codes leaves PWM behavior, signed
offset drift, directional bias and physical trip qualification unresolved.

The Station recorder uses `direct0.v3`, `direct1.v3`, `power0.v3`,
`power1.v3` and `joint.v3` as stream keys. Retain original CDR, writer
identity and source, publication and receipt clocks. Keep the recorder
framing version distinct from the measurement contract. Version native
playback by the recorded stream and check the embedded type and contract.
