# Moving railway observations · independent experiment

These are post-validation mathematics in world/deformation.py. This
module has no writer, registration, camera, live query or decision hook.
The static observational branch remains independently usable.

| Identity or quantity | Representation and lifetime |
|---|---|
| Nominal construction | Survey revision, T0, material chainage and joint numbering. No per-frame edits. |
| Calibrated model | The accepted world revision supplies the physical contact knots, corrections, axle model and signed survey columns. Binding pins its immutable model, construction, envelope, calibration, registration, source epoch and vehicle association. |
| Instantaneous railway | One Sample with exact Exposure, receipt, exclusive expiry, support identity, contiguous material interval, rigid T0 delta and sparse local knot changes. Store the original digest and the owner evidence separately. |
| Instantaneous camera | Independent T0_from_camera and the original camera support identity, sharing signed registration and image influences where applicable. A witness in pixels alone cannot establish a new camera pose. |
| Vehicle on rail | Use an upstream, unwrapped material contact s. A signed edge changes this label. The existing temporal window can condition material readings with signed clock, load and camera terms. |
| Vehicle in T0 | Sample.locate evaluates both axles on the deformed curve and composes the rigid motion. Interval.velocity is the XYZ secant of a specified body point. Compute at original exposures only. |

Supply a Sample after the external owner checks its exact model, valid
domain and evidence. Use Sample.provenance for a canonical local record.
Sample.read requires its exact original exposure. Reading the record
does not restore eligibility. Archive it with the original receipt in a
Reading's provenance field or retain its immutable references independently.
The per-frame record contains no copy of the full rail covariance.
Treat all supplied estimates as read-only. The immutable interchange
is the encoded bytes, including original timestamps and ordered columns.

## Geometry and signed effects

Apply local changes before the rigid displacement. Each knot carries
changes of contact XYZ in metres, XY tangent per metre and bank in
radians. Zero and the final knot identify the same seam. Borrow all
unmodified estimates from the physical route. Both axle searches check
the same contiguous exposed interval. No interpolation across an
unsupported gap, extrapolation into a hidden section, or default shape
can supply physical evidence. Omitted modes must be independently
excluded or explicitly unresolved. Supply externally reviewed joint
axle bounds by cause separately. No distribution is inferred from them.

The 2L.19c convention uses p = (0.208, 0.168, 0.0128) m for the test
pivot. For positive yaw about +Z, planar_delta returns translation
p + d − R p. It includes the signed pivot and lever-arm terms. The
general Sample rigid transform accepts arbitrary rotations, including
roll. Positive bank raises the +Y head. cross_level expects actual
horizontal separation, not the length along a tilted rail. Height is
linear between survey knots, with Hermite interpolation in plan and
the original chord constraint for both axles. Use a change in bank
once, never again as the same rigid rotation.

The two signed estimates for the same source use one immutable basis.
In a rigidly moving view C⁻¹ G cancels common camera and rail motion.
The direct rail and indirect contact derivatives add on each shared
column. A load or pixel which affects both can increase or decrease
the total variance. A mode persisting over time keeps its basis key
and signed coefficients at each exposure. Distinct unmodeled residuals
and weak support remain unresolved. No new process density for rail
motion is assumed.

For material point a and vehicle positions a and b at the two instants,

    X₂(b) − X₁(a) = [X₂(b) − X₂(a)] + [X₂(a) − X₁(a)].

Interval.carrier computes the second term for the first contact.
Its columns include changing shape, rotation and the uncertain label.
Do not subtract it again from an already material-relative measurement.
A scalar image displacement alone does not establish either vector.
Production of material observations stays with 2L.19c. Feed each
supported measurement once. Never feed these contrasts, a posterior,
the instantaneous T0 pose or a derived speed back into the same fit.

## Direction, timing and validity

Interval requires adjacent original endpoints and both proofs valid at
actual use. The owner must withdraw invalid evidence before any use.
For the original signed rear provide the verified rear body point and
the **fixed** T0_from_axis of the physical reference. Project onto its
first axis. Use direction −1 for a decreasing forward rear bracket and
a plane in metres (0.040 for the original 40 mm example). Positive
material s and a moving local plane cannot replace this datum. Absolute
motion of the railway itself can produce a physical plane crossing
with no material progress. This mathematical bracket cannot establish
a lap or authorize motion.

Use one integer origin for paired timestamps. Form lap intervals by
subtracting homologous, independently supported event Estimates in
that same epoch with world.rail.difference.
The shared offset cancels. Drift and differences in geometric
sensitivities survive. Overlapping smoothed estimates need
smoothing.align first. Interpolation and motion between exposures
stay unresolved. A supported varying sample is conceptually distinct
from registration replacement. Only 2L.20 can validate that distinction.
Conservative cuts and withdrawals are unchanged. The ordinary query's
T0 projection assumes the static survey. Never label it a measured
instantaneous T0 pose in this experiment.
