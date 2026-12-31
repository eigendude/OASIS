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

## Recovery and late evidence

For each association the window replays original rows in exposure time,
absolute fixes before edges **starting** at the same time. A valid segment
starts at a retained absolute fix. Both endpoints of a displacement must
be inside it. The interval between successive absolute fixes must stay
within `blind_ns`. Successive observed knots must stay within `gap_ns`.
Both limits include equality. A supported overlapping pair can carry
observation coverage to its end, but never extends the absolute deadline.
One camera can supply absolute support for another on a common confirmed
route. Cutting one camera removes only its rows and their support.

After a gap, one new absolute instant gives position alone. A compatible
second instant can come from a fresh fix or an edge starting at or after
recovery. Even at initial acquisition, an edge ending at the first fix
cannot establish earlier continuity. No historical flow can become
eligible just because a row ages out, is evicted, or is withdrawn.
Earlier rows remain available within the lag and row budget. Genuinely
delayed originals can move the start earlier when they prove the same
continuity. Removing that proof revokes its contribution again. This
rule depends on the surviving evidence, independent of delivery order
and how often the trajectory was queried. If all supporting earlier
fixes are lost, the window may conservatively lose velocity.

`Fusion.solve` exposes a single supported position at its original time.
`Fusion.query` withholds the two-component posterior until velocity is
observable. Repeating a query cannot add a measurement. A registration
expiry is exclusive, separate from the inclusive support intervals.

## Compact local queries

Use `world.retention.History(directory, max_entries=..., max_bytes=...)`
as a context manager on a single serialized writer. Give it a dedicated
local evidence directory. `history.query(tracker, now_ns)` calls the
guarded query once and withholds the result if the joint state is
unavailable. It commits the canonical full reply before returning a small
`oasis.world.query/1` dictionary for owner review. No ROS schema changes.
The compact record carries the conditional 2×2 marginal, T0 pose mean,
query, observation and anchor times, association, unresolved terms,
null absolute covariance and a SHA-256 content reference. It is a
posterior. Never insert it into a measurement window.

`history.load(reply["evidence_sha256"])` verifies and returns a fresh
copy of the full record. This includes pose covariance, cross terms,
original source bounds, clocks and signed factors. Rows can share one
immutable UTF-8 provenance object. The full record embeds each supplied
object once under its digest, so a snapshot is independently readable
after any separately retained intake record expires. The SQLite file
persists across restarts. It never restores camera validity or motion.

Limits apply to distinct snapshots and their compressed payload bytes.
SQLite indexes, page allocation and transient journals are additional.
Evict oldest records first. Duplicate queries do not renew the retention
order. A missing or evicted reference raises KeyError. Failed integrity
checks or an oversized record raise ValueError. Do not substitute a more
recent result for a missing reference. Storage failures propagate to the
observational owner and do not permit an unbacked compact result.

## Station adapter after validation

The local `StationObserver` in `world/observations.py` is downstream of
the native owner. Call the owner's additive `Intake.read_view` once per
delivery. It returns the exact receipt and validated mapping together,
or None on withdrawal. The receipt contains original bytes, SHA-256,
integer receipt and use ns. The observer checks canonical byte identity.
There is no wire change, decoder, subscriber or publisher in the observer.

```python
validated = intake.read_view(packet, publisher, received_ns, used_ns)
if validated is None:
    observer.accept(None, None, used_ns)
else:
    receipt, view = validated
    observer.accept(receipt, view, used_ns)  # Diagnostic by default
```

Keep both calls in one serialized review step. If evaluation is deferred,
supply its actual later time to the observer. Never call both `read` and
`read_view` for one delivery. The receipt-only API advances the same intake
state and does not expose the mapping. Keep proof lifetime and retirement
with the native owner. After a withdrawal even an accepted pair needs
its exact predecessor in this observer. A valid endpoint with no measured
motion supplies no edge. Neither a missing pair nor a rejected observation
implies zero velocity. In the following offline composition, withhold any
query raising `smoothing.Conflict` and keep its evidence for review.

1. Pin the basis to the full accepted camera, track, calibration, survey,
   placement, generation and boot. Use a new owner and timeline after a
   world revision or route change. Use `fixture=True` only with synthetic
   identities. The supplied `offset_m` is the confirmed unwrapped contact
   origin of the selected branch. Carry its uncertain part on common
   columns. Never infer a branch from the nearest predicted position.
2. Create one `StationObserver(tracker, history, basis, offset_m=...)`
   per binding. Its default is diagnostic. Use
   `observer.accept(receipt, view, now_ns)` once at actual use time.
   Never replay an accepted sensor time or renew validity from archive.
   A withdrawal is `observer.accept(None, None, now_ns)`. It cuts Station
   and retains a withdrawal reference. The original rejection reason and
   unsupported bytes stay with the owner, since None supplies neither.
   A mismatched view or failed write also cuts Station and propagates an
   error. Continue guarding deadlines independently on every query.
3. A separately reviewed external model may pin a `Calibration` at
   construction and supply `Weights` per packet. Validate credentials,
   supporting measurements and the ordered basis outside this arithmetic
   layer. Model digests identify that evidence. Strings alone establish
   no calibration quality. Each evaluation is bound to that exact packet
   and model validity. Use corrected exposure clocks in seconds, with
   unresolved timing effects explicit. Here the nominal synchronized time
   is the validated integer header. Apply no additional mean clock shift
   inside the adapter. Supply a separate time model upstream if needed.
4. `Noise` carries signed physical corrections in metres, nonnegative
   input bounds and unresolved terms. For each endpoint the image block
   is named `pixels/` followed by the SHA-256 of the canonical endpoint.
   Contacts use the terminal block. Edges use both, retaining signs.
   Use the contact and displacement derivative rows of a jointly
   calibrated optical model. Never infer amplitudes from LK scatter,
   corner count, the one-pixel experiment or delete-one columns. Omit
   displacement qualification to use only calibrated contacts. A flow
   lacking either the exact predecessor or an external likelihood is
   diagnostic. The packet velocity and rear coordinates never add rows.
5. A successful receipt preserves the original bytes, clocks, identity,
   model references and deadline in local history. A rejected or missing
   predecessor cannot be synthesized. A fresh terminal contact can start
   a segment. Evidence admitted before expiry can remain historical in a
   continuously renewed window. Its identity is never refreshed.
   Call `history.query(tracker, now_ns)` for the observational result.
   Never feed this view into controller, release or admission decisions.

For scheduled output and independent local storage see
[bounded observational world queries](world-stream.md).
