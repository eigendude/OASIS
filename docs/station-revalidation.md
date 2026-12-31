# Station physical qualification and optical revalidation

Offline research contract 1, 2L.20. The public entry point is
[decision](../oasis_perception_py/oasis_perception/qualification/review.py).
Return values describe evidence in a named scope. Every result withholds
release and motion. There is no launch file, ROS dependency, background
watcher, calibration write or controller path.

## What survives

A **physical certificate** identifies the vehicle, wheelbase, wheel contact
and axle relationship, surveyed local geometry, named marks and eight
distinct original observation digests. It records the accepted optically
observed range, its cells, retained uncertainty, exact reader output and
independent owner review. Camera and rail transforms are retained as the
context in which the evidence was obtained. The physical ID hashes only
the physical dependencies and original evidence. Never derive a certificate
from numerical proximity, a world snapshot or an old tracker state.

An **operating registration** binds a current camera, optical model, track
placement, observed support, implementation, exposure generation and lock.
It has an exclusive deadline. A **release** also identifies the assembly,
controller and policy. Changing an assembly alone does not change the
registration. No result from this module mints a release. The separate
world revision, survey file, world content and installed scene IDs remain
independently checked.

A [time-varying model](station-revalidation-loading.md) requires a
separate approved envelope. Individual state and observation support
expire independently of both the physical certificate and the envelope.

### Dependency and invalidation matrix

The executable graph is PARENTS. Changes follow its edges in topological
order. Historical records remain readable even when unusable. Each row
assumes that the other components retain independently evidenced identity.

| Change | Physical evidence retained | Fresh automatic evidence | Escalation when insufficient |
|---|---|---|---|
| Restart, power loss, clock discontinuity or publisher replacement | Original marks, survey, vehicle, lens calibration | New epoch, receipts, proposal and disjoint confirmation, full visibility checks | Wait for evidence. Retire old dynamics, even on rollback |
| Rigid camera move or large aim change | Rail and wheel dimensions, local reference boxes | Fixed W0 board pose, matching grid, both heads, sleepers, independent cells and renewed support | Observe if masked. Hold outside calibrated imaging domain |
| Track slides or rotates on a known plane | Gauge, profile, vehicle and longitudinal marks conditional on rigidity | W0-based camera, separately identified XY and orientation, wall clearance and shape intervals | Unknown vertical motion, bank, yaw or clearance holds. Re-survey changed parts |
| Both move | Intrinsic shape and marks only | Both transforms determined independently, checked in composition | No separation from common scene motion without fixed anchors |
| Wall, T0, print size, placement, relief, warp or registration convention | Mechanical observations in their own frame | Independent datum and board measurements, reviewed mapping | Hold. A new wall fit cannot validate its own movement |
| Intrinsics, focus, distortion, readout, crop or mode | Body, rail and physical positions | Recalibrated lens, sensor mapping, new optical equivalence study | This version holds on a changed lens or mode |
| J76, grade, bank, gauge, support, local deformation | Unaffected original dimensions | Check both heights and cross-level, gauge and profile at covered sites and adjacent joints | A changed survey requires a new model. More wheel X measurements cannot resolve a hidden Z change |
| Coupler swing, mask, RGB, Aux, glare or contrast | Physical dimensions if unchanged | Both paths, exposed apertures, actual light and support in the new domain | Additional unobstructed observations. Never extrapolate visibility |
| Body, axle relationship, wheelbase, edge offset, feature or direct model changes | Unchanged external geometry | Independently establish equivalence or select a certificate for that vehicle | Outside this certificate the conservative fallback is full qualification |
| Software, binary or configuration change | Raw data, labels, survey, declarations and rejected cases | Explicitly reviewed before/after digest and regression corpus, new measurements under one implementation | Hold pending review. No silent reinterpretation of old verdicts |
| Partial loss, conflicting evidence, withdrawn exposure | Any independent surviving original evidence | Verify exact contents and current ancestry, recover missing original bytes first | Withdraw every descendant. No relabelling or fill from posterior |
| Narrower support, bounded remaining model discrepancy | Only supported cells and invariant physical observations | Independent observations or the minimum design below | Do not connect separated cells across a gap |

Use the 82df6218 J76 survey, including the Station turn and far bridge.
J76 underside is 6.4 mm. Its two adjacent rigid pieces affect J75–77.
Preserve J0/J78 as a shared closing seam, and J27–30 on the other bridge.
The minimum W0 gap to the sleeper edge is 17 studs or 136 mm nominal.
With a 32 mm half sleeper that means a 168 mm minimum centre. The absolute
lower bound must reach 168. Upper bound below 168 faults. Straddling or
missing evidence holds. Outward motion has no upper restriction from this
rule. A ruler attached to the track cannot alone measure a wall gap.

## Measurement contract and roles

The unchanged Dynamics/20261231T001822Z/placement.py checker binds a raw
461056-byte I420 record, signed integer sensor and exposure clocks,
generation, sequence, camera mode, file hash, CameraInfo, H.264 and native
contact publication to a sidecar and the decoded exposure. Mac DDS receipt
is distinct from Station freshness. Native sensor and Stripe publisher
sequences are distinct. The same exposure supplies two processing paths.
Retain one underlying image identity and all rejected rows.

The Station camera is 640 × 480, crop (8,8,3280,2460), 7996 μs in these
archives. Preserve the full K, Brown D, optical implementation, configuration,
grid mapping, raw mode and factory lens 15424280. T0 is in the survey.
The fixed print determines C = camera_from_survey. Exposed sleepers and
surface references separately constrain T = survey_from_track. Project fixed
wall points with C and track points with CT. Rigid matrices are parent from
child. Use the candidate's composed matrix exactly once. An XY-only lock
contains no evidence of a newly measured orientation or height. For the
independent proposal interface require bounded residual yaw in radians,
height and cross-level in mm, gauge and local shape in mm, dimensionless
grade. The yaw interval must include the rotation of the supplied transform
relative to the original. Unknown effects remain explicit. No limits are
inferred from the observed distribution.

For point P, perspective coordinates are x=X/Z, y=Y/Z after transformation.
Apply the five-term Brown map in the original distortion order and then K.
[geometry.py](../oasis_perception_py/oasis_perception/qualification/geometry.py)
rejects reflections, depth behind the camera and inconsistent composition.
Transfer of an old X projects (X−o,Y,107.2) with o = 0.6302618586 mm.
The band is 88 mm above the 19.2 mm head. The independent signed reference
is the legacy axis direction dotted with this point minus the reporting
origin. Use the four extrema of X ±2 mm and Y in [171,193] mm under the
original conditional assumptions, nominal Y=187. At 144 mm the nominal
rear is 62.251209 mm and its reference box is [59.705054,64.448368] mm.
Projected corner locations show sensitivity only. They cannot certify
visibility of the intervening domain. Fresh witnessed support is mandatory.

Contact locates the wheel along the track. The stripe producer measures the
edge, side and signed rear along the legacy axis. Increasing X decreases
rear. Never infer a direct stripe from chainage. Reuse the 2L.17c
linearize and wheel_reference functions. The two-ray feature uses a sample
46 px inboard and the shifted reporting band. Preserve the original
reference-minus-reading interval [−2.061429134,+3.858836079] mm. Point
in the wheel box, nominal inside the reading interval, overlap, full
containment and unknown absolute error are five different questions.
The original gate checks overlap and support. Keep unresolved characterization
visible, without widening the envelope or treating it as an absolute bound.

| Wheel X mm | Original role | Evidence provided |
|---|---|---|
| 120 | fit | Upstream endpoint and one extremum of the original conditional residuals |
| 128 | held | Interior test near the upstream edge and the tightest nominal spacing |
| 144 | fit | Origin, sampled rest and baseline for departure |
| 160 | held | Interior check whose lower envelope must exceed 42 mm |
| 176 | fit | Downstream bracket with upper envelope below 38 mm and resolved departure from 144 |
| 192 | held | Interior check near the far end |
| 208 | fit | Other endpoint and opposite conditional error extremum |
| 144 again | repeat | Fresh return after the fit, overlapping rest interval, repeatability and drift |

This is a frozen validation design and a named-role requirement. The
checker does not fit an eight-parameter camera. It requires all eight roles
under one candidate, stripe, support and publisher epoch, ordered
separation, bounds, rest, repeat and static leverage. The owner also
requires clear first, complete 45-pair blocks, unbroken acceptance,
both specific crossing sides, both rest windows and the 144 to 176 span
strictly greater than 10 mm. Preserve the reservation of held marks.
The export adapter replays the original checker and the stricter sequence.
No retired prefix can be extended by a later good pair. A historical
STATIC_REVIEW_ONLY result still needs an accepted physical review.

The controller separately binds the surveyed track, native contact, stripe,
supported span, release and equipment. A valid rest shape requires at least
six direct fixes over at least one third second, at most 200 ms gaps and
2 mm spread in the 15–100 mm origin region. Departure needs fresh
post-output observations, the three-fix direction and progress checks,
more than 10 mm from origin and more than 4 mm over the latest three.
Keep the 1 s departure, 0.5 s progress, 40 mm plane, strict 42/38 sides,
200 ms crossing and 10/26 s passage timing rules. Static coverage cannot
demonstrate those timed events. No changes to paired installation,
inhibition, protection, supervision, authorization or cruise prerequisites.

## Transfer and uncertainty

Use separate proposal and confirmation exposures with original support,
timing and exact source identities. A recovered board pose must predict
independent print landmarks. A recovered railway must predict independently
identified exposed sleepers with at least 64 mm span and both heads at
corresponding physical X. The same pixel columns can mean different X on
the two heads. Owner verdicts include masks, both ends and coupler, full
joint apertures, seam notch, shape, width, texture and forward/reverse
closure. Apply ≤2 px, print median ≤0.8 px, grid contrast ≥20 and
bilateral contrast ≥11 without averaging away failures. A missing candidate
does not establish clear. Clear and occupied block summaries are trusted
owner exports over **all** rows. The prototype additionally validates
their counts, worst metrics, continuity, timing and lineage. An independent
stationary or ordinary-operation witness must bound each transferred cell.
A fresh independent automated alignment can supply this evidence without
manual positioning. The adapter expects the witness provider to certify
the entire declared interval. A lone point cannot imply range coverage.
The model does not join isolated cells into continuous support.

Use the world owner's signed factor convention. For a shared ordered
latent basis F, form J_a F_a − J_b F_b before propagating an uncertainty.
Only an identified statistical root justifies covariance. Reuse
Estimate.cross and Estimate.compose for joint world terms. Carry sensor
bias, datum, calibration, placement, shared pixels, compression, exposure
and absolute geometry gaps at their actual scope. Delete-one lock columns
are sensitivities only. The sidecar preserves them in their original order.
For deterministic unit-box effects on a direct and independent check,
the worst residual is |direct−independent| + sum |a_i−b_i|. The transfer
test compares that to the **pre-existing** budget for each cell. Missing
bases or unresolved systematics withhold automatic equivalence. No
independent noise estimate is created from path disagreement.

### Selecting further evidence

The certificate specifies which modes and limits are physically justified.
An interval inside its budget resolves a mode. Missing or straddling
bounds require more information. A wholly contradictory interval or
unmodelled uncertainty holds. Never use extra X points to cure a failed
correspondence, unobserved rail, uncertain depth or incoherent epoch.

[design.py](../oasis_perception_py/oasis_perception/qualification/design.py)
uses z = (X−164)/44 and columns 1, z, z², a separate return indicator,
or independent local indicators. These are alternative predeclared
sensitivity models. Global bias needs one scalar constraint. A scale change
requires longitudinal leverage. A repeated X adds no spatial rank. Bow
requires a third distinct X. A return-specific mode additionally needs a
late observation. Arbitrary independent discrepancies at all eight
observations have rank eight. A quadratic cannot rule out a local defect
at an unobserved point. Holdouts in an old study never become training
rows for a new one.

For each eligible subset S in increasing cardinality, let A select rows
of H, the unresolved mode matrix. Reject rank loss, excessive singular
value ratio or requested leave-one-out rank loss. For signed prospective
unit-box measurement effects F, propagate G = H A⁺ F_S. Test every row
against the limit using max_i sum_j |G_ij|. Choose minimum count, then
this worst radius, then condition number. Up to 255 nonempty subsets.
This is exact for that finite candidate set, stated linear reconstruction
and error model. No distribution is assumed. verify_plan uses a frozen
plan, checks measured consistency and tests the uncorrected predicted
discrepancy plus its radius. It supplies a necessary consistency screen,
not an approval or a fitted correction. A common offset does not shrink
with repeats. Revalidate all other dependencies before considering reuse.

## Persistence and recovery

[Ledger](../oasis_perception_py/oasis_perception/qualification/ledger.py)
stores original records, decisions, signatures of effects, graph edges,
validity windows and revocations in its own SQLite file. Hash the canonical
finite JSON bytes with the world/1 encoding. Add each event under the
expected previous head in one immediate, fully synchronized transaction.
Keep an independently retained latest head, original raw file digests
and the external source files. Hashes detect changes against a trusted
pin. They do not establish who made a measurement. If a crash separates
the file commit and external head update, compare the historical tail
with independent records before repinning. Missing bytes, gaps, competing
parents or unverified rollback fail closed. Read old revisions for audit.
A revocation reaches every transitive descendant. A rollback appends a
selection and requires a fresh verification in a new epoch. Keep a single
writer and issue a fresh verification event per binding. Dynamic state
always returns expired.

The caller supplies the true startup, evaluation time and epoch on a
common clock. Evaluate on use, withdrawal and at the exclusive deadline.
An offline prototype has no background timer. Validate external source
availability before presenting a trusted certificate. Keep unknown effects
and source evidence even when withheld. A corrupted sidecar must be
recovered from a pinned copy. Do not skip damaged rows. Never restore an
accepted result just by loading it.

See [replay and evidence](station-revalidation-evidence.md) and
[owner integration](station-revalidation-integration.md).

## Reusing boxcar evidence across motor swaps

[Motor evidence review](../oasis_perception_py/oasis_perception/qualification/motor.py)
is an offline extension to decision. It cannot grant a release, permit
motion, commission a replacement motor or populate an operating registration.
It consumes trusted owner exports. Digests bind content, they do not verify
physical truth or identify hardware on their own.

For the nine-unit study Garrett changes the complete motor and retains
the yellow car. No motor parts are carried over. Keep the physical IDs
on the unit and the recorded assembly, including the actual coupler state.
The original comparison had its swinging rear coupler. Removal changes
the overhang and visibility hypotheses. Do not change earlier labels.
Motor 06 has a separate incident history. A part number is insufficient.

* The lens identity covers sensor mode, K, distortion and crop. The camera
  component covers the wall reference and mount pose. Preserve new epochs,
  writer and clock checks from the underlying registration.
* The railway component includes the survey, grade, gauge, shape and current
  placement. A changed load may expose an unverified deformation. Keep the
  independent checks on both heads and the full sensing aperture.
* The boxcar identity covers the reference geometry, assumed axle relations
  and optical feature. The mount component identifies the installed unit,
  wheel set, mounting, heading, coupler and load. A setup event has a
  distinct installation ID even on reinstallation of the same motor.
* Electrical identity adds pickups, polarity, wiring, meters, driver and
  conditioning. Retain temperature, wear, usage and prior incidents in
  condition. Every setup starts without verified electrical or dynamic
  eligibility, even after a successful geometry comparison.

Start with a reviewed physical certificate. The policy is independently
bound to its digest and boxcar, with approved metric intervals and source
IDs. Compare the new unit to these intervals in SI, including systematic
and setup uncertainty. Use the independently identified inventory record
and a disjoint setup observation of wheel centres, both contact heights,
body fiducials and extents. Avoid inferring the axle offset from the same
body ray it will calibrate. A calibrated setup view can supply several
dimensions at once. Check hidden coordinates with an independent datum.
Represent extent as positive distance to the relevant end. The mount ID
retains the actual wheel set and side placement, irrespective of equivalence.

A missing or insufficiently resolved dimension yields an observation list.
A conflict, expired installation, hidden systematic or failed underlying
review holds transfer. Geometry within the original envelope can go to
review. Preserve the whole witness, dependency graph, expiry and decision
together, with evidence withdrawn on loss of any anchor. Revalidate on a
new setup, camera generation or restart. Never import the original dynamics,
cooling credit, clock deadlines or authority into a new run.

This extension preserves the original eight stripe roles. A different
experimental direct-contact design has no stripe certificate through this
interface. Its own evidence and assessment stay in Train until reviewed.
