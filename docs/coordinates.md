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

### Station and far bridges, T0-20261230-straight-1

The installation has 30 pieces and 31 joints on the straight. For
J0…J30 use X = 128n mm and Y = (17 + 8/2) × 8 = 168 mm. The first
distance is from W0 to the near sleeper edge. The second term adds
half a sleeper. Record measured centre Y minus 168 mm. Positive values
mean farther from W0. Never refit T0 from J0, the print or the camera.

| Joints | Sleeper underside, mm |
| --- | ---: |
| J77, J0…J4 | 9.6 |
| J5, J27, J30 | 3.2 |
| J6…J26 | 0 |
| J28…J29 | 9.6 |

Add a plate for the sleeper and two for the rail along the surface
normal. Intersect adjacent planes for the seam. The running centre of
J30 is (3840.3604, 168.0240, 12.7940) mm. The R40 exit declines at
2.54168% by nominal chainage. The first 22.5° bend gives J31 underside
XY = (3962.4587, 192.3586) mm. Its zero underside height and bank
come from the parent. The turn and return move with the straight for
closure. Their positions remain provisional outside the new measurements.

Generate into a new directory using
`python -m oasis_perception.train.installation PARENT DIRECTORY`.
PARENT is the unmodified December 28 bridge NPZ. Use the matching
scene and controller exports. The archive datum label preserves the
old reference. Select the installation by track SHA-256. Changing
the survey invalidates previous optical registration and controller
pairings. The generated candidate is uncommissioned.

### Historical layout at Y = 180 mm

The following table describes the December 28 parent for replay.
Its 180 mm layout target is superseded by the measured clearance.

| Frame | X mm | Y mm | Mount Z mm | Registered rail Z mm | Outgoing inclination |
| --- | ---: | ---: | ---: | ---: | ---: |
| T0 | 0 | 0 | 0 | — | level |
| J0 = J78 | 0 | 180 | 9.6 | 19.2 | 0° |
| J1 | 128 | 180 | 9.6 | 19.2 | 0° |
| J2 | 256 | 180 | 9.6 | 19.2 | 0° |
| J3 | 384 | 180 | 9.6 | 19.2 | 0° |
| J4 | 512 | 180 | 9.6 | 19.2 | −2.8624° |
| J5 | 640 | 180 | 3.2 | 12.7940 | −1.4321° |
| J6 | 768 | 180 | 0 | 9.6 | 0° |
| J30 | 3840 | 180 | 0 | 9.6 | 0° |

### Station bridge, T0-20261228-bridge-1

Garrett supplied underside heights at J77, J0 through J4 (one brick)
and J5 (one plate). J76 and J6 retain their previous heights. The
closing seam aliases J0. J77 to J0 is a level curve. The level straight
ends at J4. Mount inclination uses the rigid piece. Contact grade uses
running rise per nominal chainage, including the intersection of the two
rail planes. J76, J4 and J5 give +5.09296%, −5.00468% and −2.49532%.
The Station supports are independent of the four girder structures.

Regenerate with `python -m oasis_perception.train.bridge PARENT TRACK RAIL`,
then `python -m oasis_perception.train.export_scene CONFIG STATE OUTPUT
--reference PARENT_SCENE`. Use a separate output tree. CONFIG must contain
TRACK as `track.npz`. RAIL becomes `oasis_control/train/rail.json`. Repin
the registry and verify scene and actuator agreement in
`oasis_control/test/test_station_grade.py`. The previous archive and
generator inputs are in `~/Datasets/Train/Geometry/20261228T214724Z/`.
Historical acquisition partitions must select their own survey digest.

The parent XY, bank and registration uncertainty remain conditional.
Disturbed contact residuals from J76 through J6 are zero by construction.
The added covariance tests independent 0.8 mm support bedding and a
shared 0.06 mm per changed plate, both one-sigma sensitivity assumptions.
Reuse a single J0/J78 draw. Neither the checkerboard nor the visible
rail ridges establish a bound on lateral shift, twist or deflection.

The [room model](room.md) defines all surface mounts.
The nominal checkerboard wall plane is X–Z with the face normal along +Y.
Keep the [individual optical fits](coordinate-migration.md#checkerboard)
separate from this architectural reference.

### Station return, T0-20261230-station-turn-1

The child of the 168 mm straight changes only the J76 underside.
J73–J75 are 3.2 mm above tabletop, J76 is 6.4 mm and J77 and J0
are 9.6 mm. J78 repeats J0. Preserve the J27–J30 bridge and all
original plan coordinates. The legacy wall datum label stays fixed.

| Outgoing joint | Underside mm | Running top mm | Grade per nominal arc |
|---|---:|---:|---:|
| J73, J74 | 3.2 | 12.8 | 0 |
| J75 | 3.2 | 12.8 | +2.54416% |
| J76 | 6.4 | 15.997083 | +2.54880% |
| J77, J0 | 9.6 | 19.2 | 0 |

Each piece rises 3.2 mm over a nominal 40π mm arc. At J76 the
rail-top point has to lie on both inclined planes. This changes its
height and all three affected contact XY coordinates. Recompute both
end frames. Dividing the previous single rise in half misses this
effect. No optical observation of the return is assumed.

The inherited bedding and plate model adds 0.6436 mm² at J76 and
0.0072 mm² between J76 and J77. The shared plate contribution is
already present at other supports. Reuse it once. For fixed nominal
lengths, the [world track](../oasis_perception_py/oasis_perception/world/rail.py)
grade covariance is D Czz Dᵀ, where row i of D has −1/Lᵢ at i and
+1/Lᵢ at i+1. This is conditional on the inherited registration,
rail-top construction approximation and unresolved model errors.

Generate in separate directories. BASE is the previous bridge NPZ,
CONFIG supplies the matching room, boxcar and Hallway data, STATE is
the retained survey input directory and REFERENCE is the parent scene.

```sh
python -m oasis_perception.train.installation "$BASE" "$PARENT"
python -m oasis_perception.train.station_turn "$PARENT/track.npz" "$CHILD"
cp "$CONFIG/room.json" "$CONFIG/boxcar.npz" "$CONFIG/hallway_corners.json" "$CHILD/"
python -m oasis_perception.train.export_scene "$CHILD" "$STATE" "$CHILD/train.yml.gz" --reference "$REFERENCE"
```

| Composition input | SHA256 |
|---|---|
| Parent track.npz | 6d17fcef937cebacbf295b4580f436770383c99eaa6bc3a444f6d5566993f246 |
| Child track.npz | 82df62189e373a4999d15475155ee4b2adfe829083510337bef37134750d01a1 |
| Child train.yml.gz | 3f2a0af51be37bb5f6a7c554abc36008b08df827931019b59162de5c9a30f6a9 |
| Child rail.json | ea2b4b43ca54b5c35d9c395496d9dfdd3725409b3b9980ae62371c7d5dcdf302 |

The listed child was exported with NumPy 2.5.1 and OpenCV 5.1.0.
OpenCV 4.14 can read this file but writes a different YAML directive.
Even identical matrix values cannot substitute for the installation
digest. Preserve the compressed scene alongside the NPZ.

The renderer uses the child digest to show the surveyed return
supports. Historical scenes keep the earlier selection. Rebuild native
Scene users together. Run the StationReturn test once against the
historical installation and once with OASIS_TEST_RETURN_SCENE set to
the child scene. Keep historical controller observations bound to their
own survey. Release configuration and optical approval are separate.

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
return the wall datum. The J0 foot is (0, 168, 0) mm on the
new installation and (0, 180, 0) mm on the historical bridge.
Only physical J1 and the car need TF children of T0. Obtain the others
from the survey. `boxcar_j1 = inverse(T0_from_J1) × T0_from_car`.
With the rear at J1 the local origin of the car is 9.6 mm above J1.
Station print depth, crossing planes, stopping distances and parking
remain calibrated to their original optical and signed local quantities.

See [migration, replay checks and deployment](coordinate-migration.md),
[camera localization](camera-localization.md) and [the car model](boxcar.md).
