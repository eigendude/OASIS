# T0 and the railway

T0 is the point on the apartment wall at tabletop height, longitudinally
aligned with the original J0. +X follows the first straight toward J1,
+Y goes away from the wall toward Station, and +Z points up. The basis is
right handed. W0 is Y = 0, the common tabletop is Z = 0, and the nominal
floor is Z ≈ −735 mm.

The perpendicular wall W1 is X = 4420 mm. The installation measurement
runs 580 mm along T0 +X from J30 (X = 3840 mm), where the first straight
meets the far turn. The room lies at Y ≥ 0 and X ≤ 4420 mm. Both walls
stay fixed in T0 when the track moves.

ROS and native scene translations use metres, angles use radians.
Python track geometry uses millimetres.

The straight has 30 pieces and 31 joints. The target for joint n is
X = 128n mm, Y = 180 mm for n = 0…30. Measure perpendicular to the wall
to the midpoint between the rails at each seam. Record measured Y minus
180 mm. Positive means farther from the wall. The 180 mm offset is a
layout target pending physical verification. A lateral shift, a new
bridge or a change of grade moves the track within T0. Never refit T0
from the current J0, a print, or a camera.

| Frame | X mm | Y mm | Mount Z mm | Registered rail Z mm | Outgoing inclination |
| --- | ---: | ---: | ---: | ---: | ---: |
| T0 | 0 | 0 | 0 | — | level |
| J0 = J78 | 0 | 180 | 3.2 | 12.8 | +2.8624° |
| J1 | 128 | 180 | 9.6 | 19.2 | 0° |
| J2 | 256 | 180 | 9.6 | 19.2 | −2.8624° |
| J3 | 384 | 180 | 3.2 | 12.8 | −1.4321° |
| J4 | 512 | 180 | 0 | 9.6 | 0° |
| J5 | 640 | 180 | 0 | 9.6 | 0° |
| J30 | 3840 | 180 | 0 | 9.6 | 0° |

The [room model](room.md) defines all surface mounts.
The nominal checkerboard wall plane is X–Z with the face normal along +Y.
Keep the [individual optical fits](coordinate-migration.md#checkerboard)
separate from this architectural reference.

## Three orientations

1. **Mounting pose** — Jn is the underside center at the start of the
   outgoing rigid piece. +X is its starting tangent, +Y is left, +Z is
   the mounting normal. Form the 3D chord, apply bank about it, then rotate
   in that plane by minus half the signed turn (straight 0°, left +22.5°,
   right −22.5°). The incoming frame uses the previous piece and plus
   half its turn. Preserve the play between pieces. Inclination is
   atan2(Xz, hypot(Xx, Xy)). On a straight with zero bank, the active
   rotation is Rz(yaw) Ry(−inclination). Positive inclination raises +X.
2. **Continuous path** — `planar_tangent` is the XY derivative per nominal
   metre of the periodic Hermite interpolant at a knot. Interpolate
   `running_center` with those derivatives in XY and linearly in Z.
   Easing across the closing bend makes the derivative yaw at J0, J1
   and J2 −3.1816°, +0.8533° and −0.2287°. The outgoing mounting yaw is
   zero at every J0…J29. Preserve the spline for optical replay.
3. **Vehicle pose** — place the origin at the registered rear wheel contact
   midpoint. Solve the existing 160 mm chord to the forward contact and
   use its direction, with interpolated bank at the rear. For example,
   vehicle yaw with the rear at J0 is +0.10448°. The wheels, axles, motor
   and body mesh use vehicle-local offsets. Keep the nominal circuit
   9.909238596594932 m, positive J0 → J1, and preserve winding at J78.

A LEGO plate and the sleeper are each 3.2 mm high. A brick is 9.6 mm.
The rail adds 6.4 mm above the sleeper. At a seam with incoming and
outgoing unit normals a and b, the nearest common point of the two rail
planes is displaced from Jn by `h (a + b) / (1 + a·b)`, h = 9.6 mm.
Its dot product with **each** normal is h. On one plane the offset is
simply h along local +Z. The December survey recorded rail contacts
vertically over the supports. Keep the difference from this geometric
seam as a per-joint T0 vector `contact_residual` (at most 0.360 mm).
It preserves historical chainage and optical references. Clear it at
each affected seam for new construction until contacts are surveyed again.

| Quantity | Python Track | C++ Scene |
| --- | --- | --- |
| Outgoing underside | `joint(n)` | `Joint(n)` |
| Previous piece end | `joint(n, incoming=True)` | `Incoming(n)` |
| Nominal rail seam | `running_surface[n]` | `RunningSurface(n)` |
| Registered rail contact | `contacts(s_array)` | `Contact(s)` |
| Path derivative at knot | `plan_derivative[n]` | `PlanDerivative(n)` |
| Vehicle from chainage | `pose(s)` | `Pose(s)` |
| Level foot of any Jn | `projection(n)` | `Projection(n)` |
| Named Tn | `tabletop(n)` | `Tabletop(n)` |

The foot keeps the horizontal bearing and XY of the joint, with zero
height, pitch and roll. T1…T77 use these feet. T0 and its closing alias
return the wall datum. The foot of J0 is currently (0, 180, 0) mm.
Only physical J1 and the car need TF children of T0. Obtain the others
from the survey. `boxcar_j1 = inverse(T0_from_J1) × T0_from_car`.
With the rear at J1 the local origin of the car is 9.6 mm above J1.
Station print depth, crossing planes, stopping distances and parking
remain calibrated to their original optical and signed local quantities.

See [migration, replay checks and deployment](coordinate-migration.md),
[camera localization](camera-localization.md) and [the car model](boxcar.md).
