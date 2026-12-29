# Revisiting an optical estimate

## Production selection

The [boxcar tracker](boxcar.md#optical-boxcar-measurements) defaults to
2i2 with a 250 ms delayed stream. The perception launch supplies the
installed Hallway vector and Motor 01 configuration from
[train_tracker.yaml](../oasis_perception_py/config/train_tracker.yaml).
The registered Kinect background ships as `registered.yml.gz` beside the
scene. Its SHA-256 is
`c276126d1cc5f7b500886d6d3d2804397aaabfd3cd10471f34e2922c896ec3d7`.
It is specific to this installation. The reader converts its legacy pose
to T0. Check the startup log for `background=1` and the v3 evidence for
source 8. Missing or invalid calibration leaves RGB operation available.
For an explicit override, point `OASIS_BOXCAR_REGISTRATION` to a ROS
parameter file under `/oasis/boxcar/train_tracker`. The file replaces
the installation profile. Copy the provided YAML and change the intended
keys so that the registration and consist remain explicit.

This selects changed surfaces and newly valid returns, early guarded
Falcon registration and partial panels together. One history supplies
the causal track, scene, derived poses, twist, IMU, TF and diagnostics.
The depth sweep retains the occupancy strip for RGB vetoes. The original
volume hypotheses are skipped unless requested. Direct observations and
unversioned evidence require final registrations. In the v3 event outcome
field, apply `provisional` and `replace` with the same source and exposure
as one revisable measurement, including a replacement with no peaks.

For rollback select `legacy`, remove the background
and comparator options and set lag to zero. Restart the one tracker
container. Do not start a second tracker or enable Precision's full
observer. The packet relays and Falcon WorldCamera stay enabled.

## Shadow and delayed topics

On 2i2, `compare_legacy` optionally runs the original filter on the same
decoded images. On legacy, `shadow_background` optionally enables changed
depth in a diagnostic history with independent `shadow_falcon` and
`shadow_partial_panels` switches. Both arrangements publish only the
comparison on `/oasis/boxcar/optical/shadow` and its evidence topic.

A positive `optical_lag_ms` of 100, 250, 500 or 1000 enables
`/oasis/boxcar/optical/lagged` from the selected production history.
It defaults to 250 on 2i2 and zero on legacy. For a historical overlay,
send the exact emitted `estimate_ns` to `/oasis/scene_at_lagged` using
`SceneAt`. Only valid snapshots issued within the retained three seconds
can supply the boxcar. The observation header retains the preceding
exposure. The scene adds the segment's shared envelope squared once to
position variance. Use the original lagged message for the last contributing
exposure and deadline. Camera interpolation follows the ordinary service.
A clock rewind clears both histories, input joins and snapshots.
`/oasis/scene_at` and live TF remain causal.

Both topics use whitespace separated `std_msgs/String` fields in order.

    oasis.optical.estimate/1 filter estimate_ns deadline_ns emission_ns valid reason
    [segment_ns preceding_ns through_ns sources s v Pss Psv Pvs Pvv shared envelope]

The optional fields continue on the same line only when valid is 1.
The filter is baseline, 2i2 or shadow. All clocks use ROS ns. Emission is
sampled immediately before serialization. The state uses unwrapped
metres and m/s. P is conditional. Shared and envelope are separate
registration scales in metres. A delayed query can interpolate across
a causal loss. Check preceding exposure age and the last contributing
exposure independently. Never treat the interpolated time as a sighting.

Subscribe to `/oasis/boxcar/optical/shadow_evidence` for insertion decisions.
Each line starts with `oasis.optical.shadow/1`, sequence, emission ns and
Huber weight, then the v2 event fields. Only inserted measurements with a
selected peak have a meaningful weight. Join baseline lens diagnostics
by exposure and source. Capture the background hash and split archives
at clock resets, changed calibration, handling or lost trace messages.

### Partial color panels

Set `shadow_partial_panels` with a valid `shadow_background` to test
partial color panel support in the second history. It can run with exact
registrations alone or with `shadow_falcon`. The primary history, query
service, controller and HUD remain on the production path.

An accepted full observation anchors at most 500 ms of partial support.
A fragment needs five of twelve columns, score at least 0.64, a preceding
observation within 300 ms and a residual within 64 mm. The detector adds
`0.160 m × (1 − support) / √12` to the peak's shared allowance below
eight columns. For a resolved yellow stripe wider than 65 px, keep that
allowance even above the identity threshold until all twelve columns
are supported. This models a uniform offset over the unresolved length.
It is a scale assumption, with no calibrated coverage guarantee. Repeated
images through the same opening share that uncertainty. Recompute from
pixels to evaluate older tapes that predate the visibility test.

Even the first full color observation takes precedence for 100 ms over
a fragment with both larger conditional and larger total variance.
A `partial-reference` decision leaves the position, velocity, observation
time and anchor unchanged. When a fragment can bridge a gap, the gain
includes both alignment scales even on consecutive same-camera hits.
The fragment cannot reset the reference or renew its anchor.

All cameras screen jumps within 250 ms of a fix that exceed both 80 mm
and 2.5 conditional standard deviations before ranking alternatives.
The evidence reasons include `partial-panel` and `panel-jump`. Historical
pose replacement replays these gates, including the full-support anchor.
A later exact miss can invalidate following fragments. Inspect the
delivery tape when comparing the issued and revised estimates.

The gate assumes continuity along the railway. It cannot establish
identity through a complete occlusion or diagnose a departure. Compare
against held-out cameras before interpreting any coverage improvement.

### Early Desk and Falcon observations

The promoted tracker starts a full vehicle search on current decoded
pixels in parallel with camera processing. Source 16 uses native pinhole
Desk pixels. Source 4 uses native equidistant Falcon pixels, even though
its tags are measured on the rectified grid. The worker reuses the
independent anchor's intrinsics for speculative work. It releases a
nonempty result only after validating this exposure's frame, dimensions,
distortion model, coefficients and K. A changed lens discards that work.
A pose that wins the race goes straight to exact scoring. Each worker
retains the decoded frame until the normal exact join or queue expiry.
The sweep reuses fixed route samples. A change in camera pose or its
covariance requires evaluating both competing peaks again.

[CameraEpoch](../oasis_visualization/src/train/camera_epoch.cpp) requires
three consistent measured poses. Check static image texture outside the
swept rail envelope against an independently registered image. No chaining
of provisional poses or tracking of the vehicle as a camera feature.
The Desk anchor expires after 135 ms and must pass both the 75th and
90th percentile displacement tests. Falcon retains the original two-pixel
test. Camera uncertainty includes the full last marginal and the age
allowance from FixedMount, projected onto the local rail tangent once.
These allowances describe an image-verified stationary placement. They
do not bound all possible motion or resolve systematic map errors.

With persistent registration, query the camera history by exposure and
receipt deadline. Require an independently supported anchor, within
135 ms on Desk or 250 ms on Falcon. Use the measured pose unchanged.
An explicit prediction, an ambiguous packet or a conditional single
print cannot supply a new anchor. Motion and resets cancel outstanding
holds from that exposure. An independent measurement during motion can
still be scored at its own time. Legacy camera producers supply measured
poses alone. The legacy Falcon comparison retains its original stationary
average and 20 s placement limit. Setting shadow_falcon with a shadow
background runs that comparison on the legacy estimator.

In the v3 trace, insert provisional once per (exposure ns, source).
A replace substitutes the entire event, including an exact miss, and
replays the suffix. A retract row carries exposure ns, source and reason.
Call OpticalHistory::Retract for that key in delivery order. This erases
the preview without recording a miss. A later exact result may still
enter the ordinary three-second history. The causal tracker withdraws
unresolved previews after 250 ms. History also refuses to fold such a
preview into its base checkpoint. Neither correction alters an issued
snapshot. Replay only operations delivered by the requested deadline.

The direct observation and unversioned evidence streams use a separate
exact-only association history. Even a previously admitted preview cannot
authorize a later exact fragment. The association index on the v3 event
belongs to the causal history and may therefore differ. Track status
retains the original 100 ms recent criterion. Track publication is a
prediction to the query time and is never a new visual observation.

### Registered background

The [v3 trace](boxcar.md) adds the T0 frame to lens records. Event
fields are unchanged. The reader for unframed background version 1
converts the historical level-J1 lens and print-axis covariance on load.

Supply an OpenCV FileStorage document with string `format` equal to
`oasis.optical.background/2`, string `frame` equal to `T0`, a 1 by 66 double matrix `lens` containing
row-major K, five distortion coefficients, optical-from-T0 homogeneous
transform and 6 by 6 covariance. Include a 960 by 540 uint8 `mask` and
a sequence `depth` of 5 to 128 registered uint16 optical Z images in mm.
Nonzero mask pixels exclude parked equipment. Use a fixed, reviewed
pre-run epoch. A car present throughout the reference cannot initialize
from foreground change alone. Never refresh from an active trajectory.
Replace the file and restart the tracker for changed scenery or a
moved camera. Missing or malformed files disable changed depth with an
error. Each incompatible registration suppresses the depth proposals
and veto strip until compatibility returns. RGB and exact camera
registration continue independently. Verify scene contents separately.
A matching transform cannot detect rearranged scenery.

FixedMount needs calibration from the same placement, time epoch,
intrinsics and image dimensions. Discard the anchor on change.

## Fixed deadlines

Insert original events in availability order through the output deadline.
For exposure time t and lag L call `OpticalSmoother::At(history, t, t + L)`
with integer nanoseconds. Only the caller knows which events had arrived
by the deadline. Replaying a completed buffer at earlier deadlines would
leak late arrivals. Query before processing the next arrival. A new call
uses the current replayed associations. A previously returned value owns
its results. Use a separate history per clock and calibration epoch and
clear it on known physical interruptions or loss of on-track identity.

The return value contains the conditional mean and covariance, including
the position and velocity cross term. At zero lag add `shared * shared` to
the position variance once to recover the public filter covariance. At
positive lag `through` gives the last contributing exposure. The requested
deadline can be later. An expired preceding checkpoint yields no value.
A bracket can give an inferred historical estimate even when the original
prediction had expired. Check the direct observation stamp independently.
A later correction never refreshes the earlier measurement.

## Offline sequence

Sort one continuous epoch by exposure and source, rejecting conflicting
duplicates. Insert into the same filter. Immediately copy each accepted
result with `OpticalSmoother::Knot` before the history rolls. Rejected
events still belong in the decision log. Run `Smooth` once over this owned
sequence. There is no archive length limit imposed by the filter. Insert
any intermediate query as a prediction of the preceding posterior at
its exact time, keeping its original observation time. Apply the ordinary
expiry criteria to unbracketed predictions.

The smoother breaks at filter initialization and relocation. Split the
archive independently at external evidence of handling, invalid calibration,
a discontinuity or unresolved identity. Use a new forward history at these
boundaries too. Neither a missing frame nor a low velocity proves rest.

For each pair, solve the symmetric positive definite predicted covariance
system for the transpose of the backward gain. The conditional covariance
update uses a sum of positive semidefinite terms. In one continuous
segment, multiply the intervening gains, in time order, by the later
smoothed covariance to obtain the model cross covariance. Retain it when
differencing velocities. Conditional results assume fixed associations,
robust weights and local linearizations. Covariance intersection on flow
is an approximation. The maximum forward registration allowance is a
diagnostic, not a propagated absolute confidence interval. Keep correlated
survey, timing and calibration errors separate. Never wrap before smoothing
or extend a winding through relocation.

## Model and transition statistics for Session 2J

The [motion interface](../oasis_visualization/src/train/motion.hpp) uses a
two-element column in the order distance (m), signed velocity (m/s).
WhiteAcceleration is the permanent optical reference. The default
history has no input stream. To use an alternative, inject an immutable
model into the third constructor argument. Always pass that same
history's Motion() to Smooth when making a full archive.

Step(x, from, to) receives an unwrapped posterior and two exact source
times in ns. Its affine prediction has mean F x + offset, covariance
F P Fᵀ + Q, and current-to-next prior cross block P Fᵀ. The default
offset is zero and the white acceleration density is 0.65² × 0.05 m²/s³.
The model ID and configuration string specify that baseline. For new
models include parameters and the identity of immutable timestamped
inputs in the configuration. Resolve inputs from the historical interval
on every call, including rewind. Refuse unavailable inputs. Never read
current device state or retain a forward-only input cursor. The translation
example in [the tests](../oasis_visualization/test/train/test_optical.cpp)
shows a synthetic change at one timestamp.

A nonlinear step can give the local derivative and residual offset at
the supplied state. A statistical linearization needs an equivalent
F and positive semidefinite residual Q consistent with the predicted
cross block and marginal. An augmented state also requires adapting the
fixed-size measurement update and tests. Prediction-only checkpoints
must use the same integration partition as the forward model unless its
transitions compose exactly. Keep dynamics-only prediction separate
from histories conditioned on optical measurements.

At a frozen delivery deadline, Corrections starts at a specified
accepted exposure and source and returns the retained same-identity
suffix up to the requested time. Check Find for rejection or unavailable
history. Requery after any new insertion. No backward state lives in the
live history. The optional nextCross belongs to the earlier knot and is
absent at a segment end. With gain J at k, it stores

    Cov(x[k+1], x[k] | Y_T) = P[k+1 | T] J[k]ᵀ

Rows index the later state. Both marginal estimates use the same Y_T.
Do not join independently emitted fixed-lag states at different deadlines.
Keep the deadline separately from the last contributing exposure.
For a valid pair add the outer product of the two means in the same
order to obtain the adjacent raw second moment. For each marginal add
the mean outer product to its own covariance. These conditional moments
exclude shared registration uncertainty. They depend on association,
robust gating, flow approximation and calibration. Keep those choices
with the archive and re-evaluate their suitability before identification.

## Live route response

The production launch declares the installed yellow Motor 01 dual feeder.
There is no automatic vehicle identification. Set `rolling_stock` to the
actual consist on replacement. An unspecified, changed or unsupported
profile, legacy estimator or invalid model uses optical prediction.
The [model](../oasis_visualization/config/motor01.json) is the fixed
2J.1 response. It requires the J0 forward chainage and the same circuit
length. The installation profile covers only forward counts 59–114.
Manual and supervised operation share the same input path.

[LiveMotion](../oasis_visualization/src/train/live_motion.hpp) decodes
the Uno Timer0 setting in `/oasis/rail_scan`. It requires positive rail
polarity and positive net signed power across at least two recent exact
pairs of unfiltered feeder readings. These are evidence of drive, not a
measurement of wheel contact. Unsupported or stale inputs revert to white
acceleration. Only a confirmed zero after supported drive permits coasting
for up to 600 ms. The progress gate prevents a powered start from rest.
The 120 ms expiry is an estimator limit. No output grants clearance.

Intervals start at tracker receipt on the ROS clock. Late optical updates
reuse those boundaries. A clock rewind clears them with the filter.
A 0.005 m²/s³ engineering allowance supplements the fitted process density
for input timing and load variation. It is not a measured confidence bound.
The motion status topic `/oasis/boxcar/optical/motion` publishes query ns,
model, last scan ns, last meter pair ns, eligible count (−1 unsupported,
0 coast) and last optical ns. Eligibility alone does not imply motion.
`/oasis/station/registration` reports exposure ns, full or partial support,
intersection count, radial reprojection RMS in pixels and emission ns.

## Offline route response

For offline experiments, inject a [RouteMotion](../oasis_visualization/src/train/route_motion.hpp)
into OpticalHistory. A bare history uses WhiteAcceleration. Pass immutable
VelocityInterval rows and a RouteResponse. Use a configuration digest over
the complete tape, its clock mapping, declared consist and every response
parameter. Archive the survey digest, closure length, increasing direction,
origin and sample spacing alongside the model ID. A rigid change of world
frame leaves nominal chainage unchanged. Changing survey chainage requires
new inputs. Never infer the route from the current installation on replay.

For nonzero drive the signed target is the tape value plus the periodic
piecewise linear field at unwrapped rear position. A half step of spatial
acceleration, exact VelocityRelaxation transition and second half step give
a symmetric approximation. Each half step adds half the elapsed time times
the local field times the rate to velocity. Its Jacobian includes the local
slope. Compose tangents and transport every process covariance by subsequent
tangents. At a field knot use the right derivative. Check convergence with
smaller steps at the highest supported speed and sharpest change in slope.
Use the native exposure grid for the joint posterior. Inserting intermediate
predictions can change the partition of a nonlinear transition.

Zero target means relax toward rest without the field. Zero rate gives
free prediction with the supplied diffusion. If enabled, the progress gate
switches to free prediction with added diffusion when speed along the
declared drive is insufficient at the start of a prediction or input
interval. This avoids initiating motion from a stationary observation.
Its derivative is conditional on the mode. It cannot establish pickup,
rest or on-rail status. End a history on external evidence of handling,
loss of guidance, reset or changed calibration. Do not propagate a segment
through a known physical interruption.

Use distinct immutable tapes for retrospective application estimates and
decision-time availability. A late input may only affect a new replay after
it arrives. Keep previous outputs immutable. Use a zero-rate row for an
explicitly unsupported drive mode or leave a gap to reject prediction.
Keep latest direct exposure, state time, model version and deadline separate.
The model supplies no optical observation or operational authority.

## Auditing dual v3 recordings

Keep the seven-column Mac optical JSONL and the producer-side relay in
original delivery order. Preserve each callback's clock brackets, publisher
identity and DDS sequence separately. For a single verified producer
lifetime, feed the Mac v3 payloads and relay lines to
`oasis_control.measurement.optical_tape.reconcile`. Save the returned
sequence and path support alongside both inputs. A missing direct copy
has no Mac callback time. A relay copy cannot supply that time.

Use `spans` to locate holes and reset boundaries. Use `covers` only
with a window expressed on the producer's emission clock, expanded for
clock uncertainty and late results. Inspect reported drops and losses
upstream of publication separately. Retain invalid attempts, unresolved
associations, late revisions and exact misses. Require direct evidence
for rest and split histories at handling or calibration changes. Keep
the Station five-frame fit and delayed estimates separate from their
underlying measurements.

## Joint offline statistics

For scalar observations under a fixed association the Python
[Gaussian replay](../oasis_control/oasis_control/measurement/gaussian.py)
accepts a time-varying affine transition for every adjacent pair of
knots. Supply one continuous identity and calibration epoch per call.
The caller resolves replacement, retraction, receipt deadlines and
shared effects. Split motion propagation at the actuator edges before
constructing the transitions. Keep predictions at unobserved knots by
passing a missing value. Supply independent simultaneous observations
on adjacent knots with an identity step and zero process covariance.

Use `filter_scalar` followed by `Transitions.smooth` on the same steps.
For native-equivalent backward replay, supply the original filtered
means and covariances directly as a `Posterior`. Both implementations
store the later state in the rows of the adjacent cross covariance.
`second` and `adjacent` add the outer products of the corresponding
means. `expected_error` includes the conditional marginal and adjacent
covariance terms under a candidate affine transition. It omits the
process density and normalization, which depend on the specified model.
For locally linear transitions the moments are approximate. Keep this
retrospective estimate separate from issued predictions and withhold
independent evaluation observations from the smoother.

## Replaying direct Station contacts in shadow

The optional [receiver](../oasis_control/oasis_control/nodes/contact_shadow.py)
accepts `oasis.station.optical/1` JSON on `/station/optical/contact`.
It records the original wire payload, local Unix callback time and
classification. No launch or production topic changes are required.
The callback time belongs to this subscriber. Do not substitute detector
completion, a different host's receipt, or a camera monotonic timestamp.

Use one [ContactStream](../oasis_control/oasis_control/measurement/contact_stream.py)
per camera generation and calibration SHA-256. Join the decoded path to
the original sensor sequence and timestamp through the exact header
exposure. ROS publication sequence is a different counter. Keep the
image, calibration, support, aperture, timing and both results for audit.
Wire revisions start at one with a null parent. A successor names the
SHA-256 of the preceding payload bytes from that path, before stamping
receipt. Reject unrelated revisions. A same-revision conflict withdraws
support. With native selection enabled, a native result replaces the
decoded contribution for that exposure. A miss or unresolved variance
withdraws it. Use a separate decoded stream for the baseline.

Use `segment()` for the current uninterrupted exposure sequence. Rebuild
earlier decisions from the original arrivals. Reset stream and prior on
camera restart, registration change or clock discontinuity. Preserve late
rows outside retention in the audit log. The optional `Optical(span_ns=...,
capacity=...)` selects a bracket by elapsed exposure time for independent
quadratic fits. Adjacent fits reuse observations.

For each decision call [replay](../oasis_control/oasis_control/measurement/hypotheses.py)
with an independent prior, the retained delivery log and an affine
transition conditioned only on the electrical tape received by then.
Split at actuator edges. For each scenario propagate the nominal motion,
its Jacobian and conditional process covariance. Carry shared model
draws across transitions. Keep common registration errors separate.
Add between-scenario covariance once. Revisions correct the state at
exposure, then replay the subsequent evidence. Never count a distributed
posterior as another measurement of those same pixels.

Retain the state epoch, actual publication and local receipt, consumed
exposure identities, input revision and inclusive application watermark.
A controller replay may extend the matching scenario tape strictly after
that watermark. A stale or incompatible remote estimate cannot replace
newer local evidence. A predicted position cannot establish direct
travel, optical freshness, pickup, departure or physical rest.

## Distributed optical shadow

The [v1 receiver](../oasis_tooling/scripts/optical/receiver.py) archives each
producer's original UTF-8 JSON with its DDS publisher GID, sequence,
transport stamps and local callback time. Choose one or more `--topic`
arguments, an exclusive output path and a bounded duration in `--seconds`.
It defaults to recording only. During admitted shadow work, `--bridge`
also forwards [bounded measurements](../oasis_msgs/msg/OpticalMeasurement.msg)
to `/oasis/boxcar/optical/native`. Use the same oasis_msgs revision on
both ends. Producers can retain their existing String transport while
migrating. Use volatile best effort, eight samples per producer and
32 samples on the combined diagnostic stream.

| Topic | Source bit | Physical channel |
| --- | --- | --- |
| `/station/optical/contact` | 1 | Station local contact |
| `/nas/optical/hallway` | 2 | Hallway color |
| `/nas/optical/hallway` | 8 | Registered Hallway metric depth |
| `/macbook/optical/desk` | 16 | Desk color |
| `/falcon/optical/contact` | 4 | Reserved for Falcon |

The JSON schema is `oasis.<camera>.optical/1` for station, hallway, desk
or falcon. Preserve integer timestamps, source_id, camera generation,
sensor_ns, original sequence, exposure_ns, publisher, detector and
calibration digest. A noninitial revision must carry the SHA-256 of its
parent payload. Unknown versions, wrong source bits and oversized input
are excluded from the bridge. Archive the original bytes even on
rejection. A missing correction parent requires replay from an intact
recording. A receipt on another machine cannot fill that gap.

Each [candidate](../oasis_msgs/msg/OpticalPeak.msg) is a mutually
exclusive association of the same physical vehicle. Local scale, score,
support, conditional variance, common registration allowance and raw
pixel or depth support have different meanings. Keep the source
registration covariance, image geometry, clock mapping and aperture
evidence in the original archive. No independence follows from adjacent
frames, separate transports, or matching Hallway color and depth.
The depth corridor is optionally packed as base64 `corridor_u8` in
match, blocked, coverage order with values rounded after scaling by 255.
A quantized shadow cannot establish full-precision equivalence.

The tracker defaults to an empty `native_shadow_sources` string array.
To compare an admitted recording, set `native_shadow_survey` to its
exact track SHA-256 and supply one space-separated string per channel
with bit, camera generation, calibration SHA-256 and publisher identifier.
The registration must be valid. A changed camera lifetime requires a
new profile and replay. The optional branch shares the tracker motion
model and sees the original decoded events. An unresolved likelihood
cannot add a vote. Qualified replacements rewind only the private history.
The existing exact ledger, delayed output, track, HUD and control remain
independent of this branch. Disable the bridge and remove the two
startup overrides to return to the default configuration.

The topic `/oasis/boxcar/optical/native_shadow` carries diagnostic text.
A native row records channel, exposure, digest, bridge receipt, tracker
receipt, completion and outcome. The optional history suffix identifies
the current association, peak index, residual in m, variance in m² and
shared allowance in m. After a rejection the suffix can describe the
retained decoded result. A query row gives the matching production query
time and v3 state fields. Receipt, completion, posterior epoch and the
latest accepted optical time are distinct. No measurement from this
branch can authorize motion or refresh an operational observation.

## Direct production contacts

The 2i2 component also accepts compact producer v1 records directly.
This path is independent of the optional bounded comparison bridge.
An empty mode or `off` at startup creates no receiver for that channel.
Initialize a channel in `shadow` to allow later parameter changes.
Set the startup defaults with `OASIS_NATIVE_<CHANNEL>` and pin
`OASIS_NATIVE_<CHANNEL>_CALIBRATION`, `OASIS_NATIVE_GEOMETRY`,
`OASIS_NATIVE_TRACK` and, for depth, `OASIS_NATIVE_DEPTH_BACKGROUND`.
Use the corresponding lowercase ROS parameters without the `oasis_`
prefix. Bindings are read-only for the lifetime of the node.

| Parameter | Bit | Input | Conditions |
| --- | ---: | --- | --- |
| native_station | 1 | /station/optical/contact | v1 has no full uncertainty or geometry binding. Comparison only |
| native_color | 2 | /nas/optical/hallway | T0 color with registration at exposure |
| native_depth | 8 | /nas/optical/hallway | Metric registration, valid reference and changed support |
| native_desk | 16 | /macbook/optical/desk | Local registration check, preview or exact at original PTS |

In `shadow`, only the private history receives these contacts. In
`compare`, eligible contacts also compete with the decoded detector in
the serving history. The first exact version wins per source and
exposure. A final result can replace a preview, including with a miss.
`primary` additionally skips pending Hallway searches for exposures
already incorporated from that channel. It keeps video decoding warm
for fallback. Desk still needs local camera registration. Revert one
channel to `shadow` or `off` to stop new contributions from it. This
does not erase past measurements. Preserve successor settings when
changing startup defaults. Never promote all four channels as a group.

On `/oasis/boxcar/optical/native_delivery`, a contact row carries source,
exposure, original payload SHA-256, revision, generation, DDS and producer
identity, sequence, producer completion, callback and processing end ns,
mode, binding, clock order, variance availability, private outcome, serving
insertion and cumulative receipt and incorporation counts. The optional
suffix describes the private history. Join serving v3 events by source,
exposure and receipt to distinguish insertion from association and direct
publication. Preserve the original wire separately. Null Desk variances
retain the conditional Vision.Panel search scale and shared allowance.
Producer completion and callback are on different clocks. Only the local
callback and computation determine availability. Neither a missing depth
reference nor missing support constitutes a negative vehicle detection.
