# Optical displacement in the observational world

This is the private post-validation API for the [world runtime](world-runtime.md).
It has no transport, launch change or authority over a vehicle. A single
serialized owner per association retains the window. No value from a
posterior, display correction or prior is a measurement.

## Intake contract

The Station wire owner supplies validated `oasis.station.native/1`.
The older `oasis.station.optical/1` has a different meaning. Leave parsing,
admission and withdrawal detection with the wire owner. Use exact exposure
identities, signed contact **+s** in metres, unwrapped on a confirmed route
branch. Signed rear position has a different origin and direction. Do not
infer the vehicle, lap index or branch from nearest distance alone.

1. Obtain the current `Evidence` from the coordinator. Call
   `tracker = runtime.fusion(policy, association, wheelbase)` with a scalar
   `Estimate` in metres, typically the 160 mm axle span with any unmeasured
   tolerance declared. A different association, physical track displacement,
   installation, boot of the fusion owner or survey revision starts a new
   timeline. Never recover a dynamic posterior into this timeline.
2. After independent fresh exact confirmation, call
   `tracker.bind(camera, epoch, survey=..., confirmed_ns=..., until_ns=...,
   now=..., view=...)`. Use the first supported exposure for `confirmed_ns`.
   Renew only continuous support. The expiry is exclusive. The epoch binds the original boot, camera,
   lens, producer, generation, calibration, mount, registration, placement,
   vehicle, branch and continuity segment. Retain exact immutable evidence
   locators in `uid` and epoch, including producer and source counters.
   `view` uses the existing source bit, or zero for a source outside that mask.
3. Build `Exposure` with original sensor ns and sequence, original header ns,
   integration ns, corrected observation ns, signed clock columns in seconds
   and a globally unique pixel block. Check original producer ordinal,
   cadence, dropped frames, expiry, support and clock at intake. When needed,
   `relative.effective_time` gives an offset from the recorded header. Add
   its mean once to the integer header in ns. Carry its factors and unknowns
   in `clock` and `timing_unresolved`. Do not recenter an already centered
   exposure. Each row is conditional on the named model and on validated
   feature identity. One row per source exposure or contiguous pair.
4. Use `relative.station` with native panel pixels, measured independent LK
   dx, sensor interval and a centered `Estimate` of signed parameter errors.
   The two contacts use the same held calibration, pose and vehicle offset.
   The LK projection uses the mean side of the two panels. Joint indices
   0, 1 and 4 are contact A, contact B and displacement. Indices 2 and 3
   are rear and 5 is derived speed. For a moving lens use
   `projected_flow` with common feature, ego and tangent columns. Mark
   unresolved finite-motion, curvature, depth and blur effects.
5. Only a supported stochastic basis can weight a reading. Use
   `relative.constraint(None, A, sample.joint.select([0]),
   stochastic_basis="calibrated", bounds=...)` for an absolute. Use A, B and
   index 4 for the pair. Bind each factor name to one immutable ordered
   basis across all sources, including the stored physical rail basis.
   Include both endpoint pixel blocks with signed coefficients even where
   a derivative cancels. Leave bounds as named input magnitudes in metres.
   Preserve the one-pixel experiment and delete-one columns as diagnostic
   sensitivities. **The sealed v1 examples alone supply no calibrated joint
   noise model.** They cannot be converted by merely changing a label.
6. Call `tracker.insert(reading, now_ns)` in any delivery order within the
   retained interval. Keep receipt time monotone. Missing frames create no
   edges. Call `tracker.retract(exposure, now_ns)` to remove a specific
   endpoint and all its edges. Call `tracker.cut(camera)` on invalid lock,
   bump, occlusion or loss of continuity and require a new epoch. On a track
   or shared geometry change discard all affected histories. A conflict or
   inconsistent epoch is unavailable. Resolve through original evidence,
   withdrawal or fresh acquisition. Never retry by changing a variance.
7. `tracker.query(now_ns)` returns the compatible conditional posterior
   including the 36 fixed-axis pose terms, nested state and body factors,
   signed gains, original endpoints, anchor time, last evidence time,
   current query time and residual statistic. `runtime.consume` understands
   the extension and the older posterior. Publish at most one posterior for
   a query time in a given stream. Keep alternate histories separate.
   A single instant supports position only via `tracker.solve(now_ns)`.
   An expired or unanchored stream supplies no current estimate.

## Numerical interpretation

A `Policy` is an explicit research model. Set a lag and row cap, maximum
inter-observation gap, time since an absolute, forecast horizon, positive
white acceleration spectral density in m²/s³ and residual RMS limit.
All time limits use ns. They are neither protection nor admission settings.
The lag rebuild has a diffuse initial position and velocity and exact
integrated white acceleration increments. QR eliminates the unknown
initial state. SVD conditions on independent residual contrasts. A
contradiction in a zero-noise contrast fails the fit. The residual statistic
is a batch chi-square with the reported effective rank under the supplied
linear Gaussian model. Overlapping windows reuse residuals.

Use the same `Trajectory` for `state`, signed `change`, secant
`acceleration` and directional `passage` between adjacent observed knots.
Passage is linear interpolation conditional on a strict bracket. It does
not establish that the true plane was crossed. For an actual lap, supply
the next homologous unwrapped plane with the shared route length and datum
errors to `smoothing.lap`. Only compare compatible associations. Predict
multiple future times together via `predict(*times)`. Across two snapshots
of the same process call `smoothing.align` before taking differences or
cross-covariances. It re-expresses overlapping process increments on a
common partition. No posterior is fed back as independent evidence.

A factor matrix maps a unit latent vector to a signed correction. Sum
derivatives on the same columns before products. Conditional marginal
covariances cannot reconstruct that information. Physical bounds, unknown
calibration terms and process mismatch do not become Gaussian errors.
The full joint body covariance includes cross terms with the track and
wheelbase. The fixed-s terms in older vehicle evidence are a decomposition
only. Do not add them again to the joint result. Keep conditional fields,
absolute nulls and original bounds visible to observational consumers.
