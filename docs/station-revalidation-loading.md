# Qualification when the railway moves

**A varying measurement can retain one physical qualification.** It needs
an independently established deformation model and an observation of the
current state whose full uncertainty fits that model. An uncovered axle,
a new support condition or a hidden mode without a bound defeats that
inference. A loss of observation alone leaves the physical evidence intact.

The stationary-v2 lock remains retired. There is no accepted deformation
envelope, complete transferable certificate or authority to relax that
rule. Garrett's report that the track can move under a train motivates
testing load response. The recorded image pair alone cannot identify
a mechanical cause. This study requests no further observations.

## What failed at 120 mm

The [replay](station-revalidation-evidence.md) verifies the sealed clear
and occupied exposures, their exact lock and every visible running-head
residual. The wall print changes at most 0.055 px native and 0.050 px
decoded between medians of 45 images. Native vertical template shifts
at material X of 32, 64, 352 and 384 mm are −2.049, −1.574, −0.293
and −0.171 px. Stable print and differential rail motion favor a railway
change relative to the print over a simple camera shift. They cannot
exclude a print error, perspective, support movement or loading.

The owner's common Y intervals miss by 1.006 mm at the held camera and
height. Best observed joint XY and XY with yaw peaks were 2.661 and
2.620 px across 14,400 visible head readings. Clear alone peaked at
1.956 px. In the occupied state all five near columns U572 through
U612 exceed 2 px in each direct path and exposure. Contrast is at least
58 native and 55 decoded from U562 onward. Neither a coupler mask nor a
light change can be used to delete those measurements.

## Constrained local shape challenge

[loading.py](../oasis_perception_py/test/qualification/loading.py)
reuses frozen optical data, the original five-mm V(U) interpolation,
and the J76 contact knots. No feature detection, pose recovery, new
railway registration or change to Station takes place. This is a
retrospective development experiment. The data informed the hypothesis.

Use A = J77, O = J0 = J78 and B = J1 at the nominal sleeper plane. The
archive supplies their coordinates. Shift the common 9.6 mm survey level
to the 12.8 mm optical sleeper plane. Keep the running surface at a
6.4 mm local offset. Fix A and B. Project O onto the line AB at P, and
let u be the unit direction of AB. Then

    O′ = P + (O − P) cos θ + [u × (O − P)] sin θ.

This preserves both adjacent chord lengths and shared closing position.
Use the branch continuous through zero. The longitudinal axis of the
straight becomes the unit vector along O′B. The transverse axis is the
horizontal normal with positive Y, and the up axis completes a right-handed
frame. Rotate about B on the J0 side, keeping gauge 40 mm, zero bank and
the other straight members fixed. No camera or per-column adjustment.
Preserve J76, both bridge profiles and all original survey terms.
Holding the chord does not prove that the curved piece, end tangents,
sleepers, bedding or join allow this rotation. In particular, one
predicted J1 head-end change is about 0.141 mm in the closed example.
An independently supported seam tolerance would be needed. The occupied
test sees the ends and leaves the joint region hidden.

For each hypothesis select one endpoint displacement by the minimum
sum of squared image differences at the four native sleeper templates.
Search −5 to +5 mm in 0.01 mm increments for diagnosis. Neither the range
nor the grid is a physical limit. Reserve both heads from that selection.
Score **all** 3,780 visible occupied readings, using the original state
mask. The clear geometry stays unchanged for each row. The multiple
frames, decoded copy and missing-join control provide no independent load
cycle. No table entry qualifies a lock.

| Hypothesis | Selected J0 change mm | Peak sleeper px | Peak head px | Over 2 px | J77 chord change mm |
|---|---|---:|---:|---:|---:|
| Held geometry or closed downward response | 0 | 2.060 | 3.595 | 516 | 0 |
| Lateral freedom with J1 fixed | Y −1.45 | 1.319 | 2.008 | 2 | +0.291 |
| Vertical freedom with J1 fixed | Z +2.22 | 0.605 | 2.265 | 476 | +0.039 |
| Both chords preserved | Y +0.200, Z +2.19 | 0.749 | 2.079 | 78 | Numerical zero |

The two open examples deliberately drop the J77 constraint. The lateral
example also has a hypothetical minimum centre of 166.903 mm under the
nominal transform. No physical clearance violation has been measured.
The best sleeper-selected closed case has near peak 1.860 px. The 78
remaining failures are all on the far head, 49 native and 29 decoded.
Upward displacement in this model is a hypothesis. Downward sag with
these constraints chose zero movement.

After freezing that result, a separate sweep inspected the heads.
Eight points at +1.99 through +2.06 mm fit the numerical sleeper and
head limits. The minimum head peak is 1.974 px. That 0.026 px margin is
not an uncertainty allowance. Selecting any of them from these images
would train on the checks. No identified unloading, physical height,
seam, cross-level, support tolerance, absolute W0 evidence, continuous
timing or independent future verification follows from this sweep.
The [interactive review](file:///Users/garrett/.local/state/oasis/2L.20/review/index.html)
shows the head tradeoff. loading.json contains all 1,001 trials.

## What the camera can establish

For one scalar physical response, let a row represent a distinct
physical state. Consider the columns constant, normalized time, a possible
lasting step at handling, and a known load influence. The clear/occupied
design has rank 2 of 4. Even treating the incomplete recording and its
retry as distinct times gives rank 3. The step and load columns coincide.
Replicating frames cannot change that. Alternating known load states
[0,1,0,1] at successive times gives rank 4 for this particular model.
This is a synthetic rank example. It does not identify hysteresis,
moving axle interactions, unknown stiffness, or multiple step times.
An admissible study must independently identify the load regime,
validate reversibility and unloading on excluded evidence and bound
the relevant modes across positions and directions. A temporal posterior
or the tracked vehicle itself cannot be the load truth.

Let H map admissible perturbations to the visible landmarks and G to
all critical quantities under the vehicle and at the joints. A necessary
local test is ker H contained in ker G, equivalently rank([H over G])
equals rank H. Check the scaled condition number against an independently
justified limit, then propagate the signed common factors and deterministic
uncertainty over the entire nonlinear domain. Rank alone provides no
accuracy guarantee. A second geometry producing indistinguishable pixels
must remain in the feasible set unless independently excluded.

[probe.py](../oasis_perception_py/test/qualification/probe.py) grants an
optimistic direct height observation at each of the four visible X, fixed
J3 and piecewise linear changes at J0, J1 and J2 spaced 128 mm apart.
For that idealized case H has rank 3 with condition 4.266. Height at
120 uses signed coefficients −1.75 and +2.75 on X32 and X64. An
independent unit-box error can be amplified by 4.5 at 120 and 4.6875
at 168. Shared effects must retain their signs. The probes at 120, 168,
244 and 268 use the axle offsets 0, 48, 124 and 148 mm. The separate
160 mm tracking chord ends at 280. None is an inferred pose.

Add a triangular displacement centred at 120 with zero value outside
112–128 mm. Every visible sleeper measurement remains identical, while
the critical rank rises to 4. This is a counterexample if that freedom
is physically possible. An independently validated rigidity or curvature
bound could limit it. Unknown cross-level is similarly invisible to
centre heights. Three heights plus three bank terms require six modes.
In a normalized ideal example both heads at the same material X can
supply rank six. Actual V(U) samples at identical U differ in X and
mix lateral, vertical, roll, depth and camera effects. No such direct
height observations or bounds have been established in these data.

## Persistent identities and instantaneous evidence

The [qualification adapter](../oasis_perception_py/oasis_perception/qualification/loading.py)
uses an independently pinned station.envelope/1 decision. The
[executable example](../oasis_perception_py/test/qualification/dynamic.py)
is entirely synthetic. All example clocks, limits, independently
certified summaries and owner approvals are test doubles.

| Layer | Durable identity or lifetime | What changes |
|---|---|---|
| Construction | J76 world, build and survey digests, J0/J78 seam, both bridges, W0 and board | A verified rebuild, permanent profile change or shifted datum requires fresh physical review of the affected construction |
| Vehicle and measurement | Original marks, vehicle geometry, axle model, lens, feature, signed rear model and qualification IDs | A camera move needs a new optical registration. An unrelated assembly change leaves calibration alone |
| Model | Review digest, contributing observations, load phases, joint envelope, critical modes, independent ground truth, limits and signed basis | Keep across an in-domain state change. Retire on contradiction or construction revision |
| State | Per-terminal camera and railway transforms, sparse knots, original packet and state references, clocks and exact source epoch | Expire at loss, restart or deadline. Never mint a new survey for a frame |
| Support | Independent witnesses, fit/check partition, mask, visible material extent, timing, bounds and exact terminal | Expires exclusively. Never reuse across a gap, replacement or stale reply |
| Decision | Ledger event with dependency links, affected scope and original evidence | Withdrawal retires descendants. An old decision remains auditable |

A valid domain is a **joint inner envelope** in SI with bounded error at
all required locations and load phases. The caller must prove that every
combination inside a declared box is admissible. Independent marginal
extrema do not establish this. For a coupled or nonrectangular domain,
certify a contained cell with joint bounds or withhold support. The
measurement side must supply an outer bound including timing error,
shared effects, hidden geometry and model mismatch throughout the footprint.
One-sigma covariance alone is insufficient. Missing factors, unresolved
systematics or an unknown change remain explicit.

* Establish translation and yaw with independent fixed-wall camera
  evidence and material landmarks. Reobserve through camera and railway
  changes. Preserve the absolute lower bounds of 0.136 m to the sleeper
  edge and 0.168 m to the nominal centre over the affected straight.
  The wall rule gives no outward maximum. Observability still limits use.
* Establish deflection, differential support motion, seam opening, gauge,
  cross-level, roll, pitch, local grade and curvature from physical
  construction evidence and independently checked profile measurements
  at the affected supports. Include the common closing seam and both
  sides of the adjacent pieces. Vertical and bank changes are independent
  of a fitted XY shift. A rigid displacement that persists can be rebound
  after independent confirmation if construction is equivalent. A lasting
  profile change withdraws the affected model.
* Bound rate, load range, hysteresis, transient and residual displacement,
  occlusion, exposure integration, camera motion, axle-to-body response,
  direct rear error and signs using independent physical references.
  These limits require physical evidence and operation-specific review.
  No such limits were derived from the maxima in this study.
* At each terminal require original timestamps, sensor and receipt clocks,
  an independently supported time conversion interval, source generation,
  association, continuity and an exclusive validity deadline. Separate
  the native and decoded checks. Preserve failed apertures, missing
  correspondences, mask extent, shadows, couplers, closure and contrast
  verdicts. The active landmarks must be free of excluded pixels. Never
  infer hidden coverage from the convex hull of visible endpoints.
  Require a certified profile, independent held groups, both axle and
  interior bounds and the full uncertainty inside the approved envelope.
* Use the 2L.17f material convention. Sparse local XYZ, XY tangent and
  bank changes precede the rigid map with translation p+d−Rp. Keep the
  2L.19c pivot (0.208,0.168,0.0128) m distinct from the J1 diagnostic
  hinge. Positive bank raises +Y. Keep T0_from_camera separate from a
  pixel witness. Do not conflate signed material displacement, T0 velocity,
  legacy signed rear or a physical-plane crossing. Preserve one ordered
  signed basis across exposures. The owner retains all propagation.

## Evaluating changes

Run activate only on a new review. It first calls the independent static
decision and respects every earlier failure. It requires the trusted
envelope pin, independently reviewed model, excluded load study and
unloading evidence. A positive stationary review alone still awaits
independent terminal support. Segment.inspect checks evidence, without
estimating state, for an exact terminal and returns a new support ID.
Segment.eligible checks that ID, the clock, monotonic time and deadline.
The owner must also gate pending work through the serialized barrier.

| Observation | Result | Consequence |
|---|---|---|
| Changed in-domain state with all checks | supported | One physical ID, new short-lived support, no manual placement |
| Missing, masked or ambiguous support | observe | Retire this segment, predecessor and pending results. Preserve the model |
| Old epoch | stale | Ignore without cutting the replacement |
| Contradiction or uncertainty extending past an envelope limit | outside | Withdraw the binding. Review affected model if the contradiction persists |
| Proven construction change | invalidate | Retire dependent histories and model. Preserve unrelated mechanical evidence |
| New independent confirmation after a loss | await_support, then supported | New epoch and registration after closure. No bridge across the gap |
| Residual physical mode with all other checks adequate | one or subset | Use the predeclared independent design. This supplies no authorization |
| Changed vehicle outside the certificate or eight independent local errors | full | Use the full owner process unless equivalent original evidence is recovered |

Record the approved model as a decision with edges to the certificate
and study originals. A verification depends on both that model and the
certificate. Withdrawal of verification alone leaves both intact. Retiring
the approved model withdraws dependent verification without erasing the
mechanical evidence. The ledger regression exercises this after reopen.
Use the current trusted head and revocation index on every activation.
The caller supplies the actual previous closure, current epoch and
source authentication. A raw dictionary or an old pin by itself cannot
prove current status. Never reconstruct an active segment on restart.

All decisions are private and observational. No event enters a current
controller, cancels a retirement or replaces 2L.16's criteria. No native
work, query storage, fusion implementation or per-frame publication was
added. A future path for a genuinely moving railway requires separate
owner review. This prototype deliberately requires an independently
verified starting registration.

### Offline cost and compatibility

On the local Mac, medians across nine batches were 114 ns for a cached
eligibility check, 136 μs for a synthetic terminal summary and 3.07 ms
for full event revalidation. Each batch used 100,000 checks, 12 summaries
or ten activations. The separate withdrawal barrier measured 132 ns.
These timings exclude acquisition, transport, tracking, state estimation,
persistent archive work and scheduling. They are not a 30 Hz deployment
test. Keep rank tests, model reviews, replay, reconstruction and database
access off the query path. An authenticated summary can be referenced
by handle in review without new wire fields.

The sealed 2L.17f rail-v1 manifest digest is
2583de8d98249291811b08f4875befd27c875c960c6b8af99578eb84be9a0d22.
The three synthetic packets match their source digests, epochs and
exposures. All three are withheld for unknown load and shape and absent
joint axle bounds. Their compact examples are distinct from native/1.
See [verification and reproduction](station-revalidation-evidence.md).
