# Independent views of a moving railway

A second view can distinguish two explanations of a visible rail shift.
It only constrains a hidden axle if it sees something that differs between
the candidate physical states. A wide span of visible sleepers can leave
both axles unsupported.

This is an offline design check for [physical
revalidation](station-revalidation-loading.md). There is no runtime hook,
new sensor requirement or change to the registration retirement rule.
The [local investigation](file:///Users/garrett/Datasets/Train/Vision/20261231T075339Z-Station-multiview/README.md)
contains the sealed input identities, camera comparison and replay.

## Which pixels constrain which quantities?

Use [multiview.py](../oasis_perception_py/oasis_perception/qualification/multiview.py)
on a frozen exposure and calibration in an offline review. Work in a
section frame with +X tangent in increasing material chainage, +Y away
from the wall on the first straight, and +Z up. Express lengths in one
unit. Project each feature at its own depth and station.

* A labelled point supplies two pixel coordinates. Stack the two rows
  of its projection derivative across views for XYZ triangulation.
  Independent evidence must fix material identity. A periodic sleeper
  pattern alone cannot fix the index.
* An unlabelled edge supplies only its normal displacement. Given the
  local projection derivative J, remove the image tangent J[:,0] with
  a perpendicular unit vector n. For a regular visible running edge,
  head_row returns n·Jy, n·Jz and side × n·Jz / 2. The last coordinate
  multiplies the height difference across the actual horizontal gauge.
  Positive cross-level raises the +Y head. The local model holds gauge
  fixed and measures lateral displacement at head height. Include extra
  geometry modes if gauge, section shape or contact height can change.
* At one station three independent scalar directions are necessary for
  lateral motion, lift and cross-level. Both sides must participate.
  More angles on one head still see the same sum of mean and half the
  difference. Twist needs cross-level at separated stations. A rigid
  yaw needs distinct labelled longitudinal locations. Local curvature
  requires intermediate information beyond the two ends.
* Give free camera motion, timing, support compliance and any admissible
  hidden deformation their own physical columns. A stationary table or
  wall witness constrains camera movement. Alignment to moving track
  cannot supply that same independent check. The suspended J1 feeders
  and attached J0 bar cannot witness the tabletop.

## Test the actual contrast

Build H from the visible rows and C from the quantities a decision needs.
Use resolution(H, C) with common units within each norm. A missing output
defaults to all modes. If some vector d satisfies H d = 0 but C d differs
from zero, the result has hidden_mode set and gain absent. Otherwise gain
is the spectral norm of C H⁺. It bounds first-order output error for a
given **joint** Euclidean input error. The full-rank identity case gives
the reciprocal weakest singular value. Condition and gain answer
different questions. A small projected tangent or poorly separated
outlines can make a numerical rank unusable in an actual image.

For shape modes defined at knots, include an independent deformation
between knots unless an externally validated bound excludes it. Repeat
the analysis for each mask and each held-out partition. A null result
for a mode outside the span of the chosen model cannot be ruled out by
a good residual on that span. Exclude any observation withheld by its
owner. Never create extra precision from two decodes, copied edges,
overlapping flow, a posterior or multiple timestamps of one placement.

## Admission and evidence lifetime

1. Freeze the survey, vehicle and lens identities, actual support layout,
   model, operating domain, observation roles and error budgets. Keep
   the original physical evidence and independent held-out checks
   available beyond history eviction. The survey and static calibration
   can survive loss of current registration.
2. Require a camera reference independent of the moving railway and
   vehicle, plus held residuals away from the pose fit. Verify view,
   distortion, clocks and visibility for the actual exposure. Combine
   signed shared calibration, pixel, load and clock effects through the
   world API. Keep deterministic bounds and unresolved effects separate.
3. Establish an external joint bound on changes at **both** axles,
   inter-support shape, wall clearance and every affected datum under
   loading, unloading, handling and settling. Validate with independent
   physical truth over the claimed domain, including masks, reversals
   and support loss. No optical rank test establishes such a bound.
4. Compare material position at two exposures only when each has its
   original proof, the same valid association and continuous support.
   The displacement of a fixed body point in T0 includes carriage by
   the track. A train fixed to the moving track can cross a fixed plane.
   An unlabelled moving rail profile cannot determine material progress.
5. Recompute geometry, admissible masks and qualification on events.
   Each use checks the actual binding, exposure, age, mask, local
   support, independent evidence and withdrawal state. Gaps withhold
   eligibility. Never interpolate across a cut. Apply and acknowledge
   [withdrawals](station-revalidation-integration.md) before queries or
   release of pending results. Reacquisition needs a new supported
   segment. Retired registrations stay retired.

The original 2 px limits, 17-stud minimum wall clearance, independent
commissioning evidence and all protective limits still apply. The helper
supplies no acceptance threshold, calibration update or motion decision.

## Checking a wheel reference

Keep the operator's mark, estimated alignment uncertainty and original
role immutable. The physical quantity on the straight is the running
contact below the rightmost axle in [material
coordinates](station-operation.md). Index the double sleeper by both
edges and the staggered near metal joint. Its centre, a bright wheel
tangent, a dark cap, the stripe and a rail contact are different
features. Equal image columns generally imply different physical X
at different depths or heights.

An independent placement check needs a known end and side, evidence of
the axle centre and rolling surface, a unique material index and a
current transform between them. Distinct ordered wheel spacing can veto
a duplicate match. Apparent spacing in a rendering is insufficient as a
physical calibration. Withhold an independent vehicle feature and rail
witnesses. Explicitly test competing identities, perspective, gauge,
lateral play, yaw, height and common calibration errors. A difference
between two occupied states can be observable even when neither absolute
position has an adequate bound. Preserve that distinction in the result.

A discrepancy is a reason to withhold the affected comparison. Do not
round it to another mark, change a fit or holdout role, infer operator
intent or retire unrelated construction evidence. Using the measurement
being qualified to generate its own reference would invalidate the
check. Any replacement of an operator estimate needs prior independent
physical validation and separate acceptance by the commissioning owner.
