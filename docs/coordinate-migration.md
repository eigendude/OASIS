# T0 migration and validation

See [frame definitions](coordinates.md) and [mounting a print](room.md).
The asset datum `wall-180mm` identifies this registration. It freezes
the architectural axes and the **provisional** initial track placement.
A future survey can correct installed objects without moving T0.

## Conversions

Write A_from_B for the active rigid map of B coordinates into A.
The measured level J1 grid had +X down the long straight and +Z up.
Checking the axes gives the identity rotation to T0. Add
(128,180,19.2) mm to an old **contact** position. Add
(128,180,9.6) mm to a historical J1_base position. The current physical
J1 is the outgoing underside pose. These old transforms are frozen,
including when a future bridge changes the joint.

The earlier print-derived WORLD axes differ. Evaluation of
T0_from_level × inverse(WORLD_from_level) gives this transform, rounded
for display with translation in metres. Use the full asset for arithmetic.

```text
 0.99730971 -0.00726187 -0.07294250 -0.33902989
 0.00444696  0.99924178 -0.03867938 -0.00534094
 0.07316808  0.03825095  0.99658582  0.34204126
 0           0           0           1
```

The determinant is 1. Premultiply object poses by the world change.
Postmultiply optical-from-world matrices by its inverse. Points use
Rp+t. Directions, normals, velocities and accelerations at the same
point use R. Transform covariance and cross blocks as A C Bᵀ, using
block rotation for each XYZ or fixed-axis rotation. Moving the point
of application through lever d uses the 6D Jacobian with diagonal
identity blocks and upper-right −[d]×. For a moving rigid body add
ω×d to velocity and α×d + ω×(ω×d) to acceleration when changing points.
The scalar route estimates remain at the same rear axle station.

The shared J1 alignment uncertainty is expressed at the underside
using the former contact's 21 mrad angular floor and XYZ-angle cross
terms. The 237 by 237 joint covariance includes the common displacement,
even across the closing seam. The camera solve uses conditional print
marginals and cross blocks, then adds alignment once at the camera.
The architecture fixes a coordinate convention, without removing
measurement uncertainty.

## Inventory and compatibility

| Producer or persistence boundary | Conversion and consumers |
| --- | --- |
| Python `coordinates`, `Track`, `model` | `oasis.track/2` stores underside, turn, bank, Hermite derivative and contact residual. `oasis.boxcar/2` stores surveyed keys and optical corners. The side and end panel templates, wheel, motor, axle and body offsets stay local. |
| `export_scene`, native `Scene`, `RailSurvey` | `oasis.train/2` carries datum, frame and joint convention. TrackJoint separates mounting center, orientation, running center and derivative. Update TrackSurvey, SceneAt and their generated type support together. |
| LandmarkMap, WorldCamera, HallwayRegistration, observer | Physical board and keyed tag poses in T0. Preserve separate Station, Hallway and Falcon optical registrations. Desk uses native calibrated pixels. The camera-local Kinect depth mapping remains unchanged. See [the room audit](room.md). |
| SceneAt, TrainTracker, TF, stop_location | Exposure-stamped scene, J1 static TF and car TF in T0. The explicit local car estimate is relative to physical J1. Live reporter requires a complete T0 survey. Chainage, winding, crossings, braking and parking remain unchanged. |
| HUD, Hallway orbit, TV | Carry tabletop, three desk meshes, guards, bridge openings, rails, swivel panel, orbit axis and follow target in T0. The visible floor is nominal. Camera, depth and mesh offsets remain local. |
| TV persistence | Read tagged `oasis.tv/2 T0` state. Only an explicit `legacy_j1_file` can supply a missing T0 pose. Preserve the original stamp and old file. |
| Replay | SHA-pinned December 18 and 19 NPZ editions convert in memory. An unrecognized untagged asset fails. Observer schemas 1, 2 and 3 identify WORLD, J1_base and T0. Check original artifact hashes including the v3 room or overlay. |
| Optical logs and background | The v3 lens row names T0. Earlier v2 print and level covariance axes need explicit selection. The native reader converts `oasis.optical.background/1` at load. Version 2 requires a T0 header. Never relabel ambiguous files. |

In a sourced checkout, convert an archived pair to a **new** directory
with `python3 -m oasis_perception.train.coordinates SOURCE DESTINATION`.
Use the original hashed files for sealed replay. For lens rows use
`python3 -m oasis_perception.train.archive TRACK.npz v2-print INPUT OUTPUT` or
`v2-level` according to the recording revision. The original ROS bags
require their original message definitions at the decoding boundary.
Keep the concurrent dynamics study on its immutable source and inputs.

## Numerical checks

The comparison used an immutable pre-migration snapshot (078efb299)
and the matching installed rail table. Each reported maximum is a
numerical difference, separate from physical measurement uncertainty.

| Check | Result |
| --- | --- |
| All 79 entries, including J78 | Chainages, plan slopes and seam closure unchanged. Mount and registered rail centres agree to 4.45 × 10⁻¹⁶ m after changing datum. |
| Periodic cubic | Maximum derivative-equation residual 3.42 × 10⁻¹³. The neighboring bend explains the alternating straightaway headings. |
| 4,955 samples every 2 mm | Maximum rear difference 9.10 × 10⁻¹³ mm, front and relative poses 1.82 × 10⁻¹² mm, rotation entries 1.14 × 10⁻¹⁴. |
| Camera geometry | Station transform difference 4.17 × 10⁻¹⁷. Registered rail pixel differences at most 6.83 × 10⁻¹³ px across Station (5 in frame), Hallway (79), Falcon (79) and synthetic overhead Desk (79). |
| Optical landmarks | Station board-to-camera and intrinsic matrices unchanged. Retained Falcon corners agree within 8.89 × 10⁻¹⁶ m, Hallway re-fit within 2.97 × 10⁻⁹ m. Nominal constrained paper is separate. |
| Covariance | Maximum difference between corresponding contact marginal entries 1.05 × 10⁻¹⁷ m². Tag centre covariance unchanged. Tests exercise shared alignment, hinge and transport cross terms. |
| Installation change | Raise J0 by 32 mm, shift laterally and bank by 0.04 rad. Recompute the affected seams. Cameras, independent landmarks, T0 and tabletop stay fixed. |

Replay used the five December 18 position groups and the J1 check,
verifying original input hashes. Of 198 comparisons the same 59/61
Hallway, 2/53 Station, 30/42 Falcon and 30/42 fused observations
were accepted. Camera masks, misses, flow predecessors and position
sigmas matched. Maximum position and speed differences were
1.62 × 10⁻⁷ mm and 1.95 × 10⁻⁶ mm/s. This checks the frozen optical
pipeline. Physical dynamics were not remeasured.

The local ROS test restamped a frozen Station image, used the real
tracker and Mac reporter and checked all joints, running centers,
orientation, chainage, covariance diagonals, T0 → J1 and the SceneAt
exposure stamp. The rear was 0.130 m from J0 between J1 and J2.
A 12-entry overlay removed ID 1, reversed the survey and added tag36h11
10 and 42 plus tag25h9 10. Synthetic image detection, camera-local TF,
both Hallway pose solvers and HUD ink were checked on loopback. Camera
position error was 1.1 mm for the rendered fixture. These checks do
not measure host latency or sustained frame delivery on the fleet.

## Checkerboard

W0 and the nominal checkerboard are exactly at Y = 0. The calibrated
measurements below concern the **same paper**. They disagree. Signed
depth uses n·(J1_contact − print_center), with the contact at
(128,180,19.2) mm. The final column is independent of in-plane rotation.

| December 18 optical solution | T0 centre in mm | Normal off +Y | Depth mm |
| --- | --- | ---: | ---: |
| Shared room bundle | (215.59, −2.70, 98.03) | 1.112° | 181.592 |
| Hallway alignment | (185.77, −3.16, 101.18) | 0.250° | 183.397 |
| Station rail fit | (202.11, 26.93, 123.57) | 3.639° | 156.496 |

Station's normal is (0.02910, 0.99798, −0.05641). The 23.50 mm
difference from 180 mm is too large to explain by normal tilt alone.
The Station study used 25 mm squares, 16 mm sleepers, 128 mm spacing,
40 mm gauge and an assumed 6.5 mm drop below rail top. Free half-gauge
gave 18.32 mm and depth 156.63 mm. The recorded 185 mm trial increased
median absolute sleeper residual from 0.180 to 3.229 px and the two rail
errors from 0.163/0.126 to 0.891/0.969 px. This identifies a disagreement
with the image model. No independent tape survey resolves it yet.
Measure W0 to the centre of each seam J0…J30 and record paper standoff,
backing and gauge before fitting any new absolute alignment.

### Joint camera and plane study

Used original corner observations in the December 18 Falcon tag survey,
including the Hallway exposure, with existing fisheye and plumb-bob
intrinsics. Of 29 views, 26 see at least one verified wall print.
Jointly optimize 17 training poses, paper poses and common edge length,
then estimate each of nine held-out camera poses from the checkerboard
only. The free and common-plane fits share initialization and robust
loss. The latter has a common board-to-W0 alignment nuisance term.
W0 itself stays fixed. The archived all-view solution supplied starting
values. This limits independence even when residuals are withheld.

Use the recorded observation sigmas, a shared Falcon calibration-fold
perturbation, 152 ± 4 mm edge prior, one pose per merged exposure,
35% within-quad common displacement and an effective board sample cap
of 48. Plane priors of 15 mrad and 3 mm, and mounting tolerances of
1° and 2 mm, are sensitivity assumptions. Hallway intrinsic systematics
and actual print flatness remain unresolved.

| Euclidean corner error in px | Free RMS | Plane RMS | Free median | Plane median |
| --- | ---: | ---: | ---: | ---: |
| Training, 120 corners | 1.396 | 1.399 | 0.764 | 0.760 |
| Withheld exposures, 52 corners | 7.948 | 8.047 | 2.239 | 2.054 |
| Withheld ID 9, 16 corners | 11.426 | 11.346 | 1.631 | 1.631 |

For the last row exclude ID 9 from the joint solve, locate it from
training views 35 and 41 with those cameras fixed, then score different
exposures. The constrained test maximum was 27.61 px. ID 5 has weak
support. The mixed held-out results and absence of independent range
measurements argue for retaining production optical calibration.
Keep these historical residuals tied to the specific old observations.
New mounts start with their physical geometry.

## Coordinated deployment dependencies

This is a source migration only. Plan one compatible revision across
the following dependencies before any future rollout.

* Rebuild `oasis_msgs` and downstream C++, Python and generated type
  support, including `oasis_drivers_cpp`, `oasis_perception_cpp`,
  `oasis_visualization`, `oasis_perception_py` and `oasis_control`.
  Update relays, recorders and external readers of TrackSurvey,
  TrackJoint, AprilTagMap, AprilTagMapEntry and SceneAt. Pair the NPZs,
  room file, native scene, meshes and any overlay. Keep camera
  intrinsics and raw recordings unchanged.
* MegaPegasus runs the oceanplatform container, LandmarkMap, TrainTracker,
  Station and Desk WorldCamera and Station HUD. Convert any historical
  desk XYZ by (0.128,0.180,0.0192) m, leave Rodrigues angles unchanged
  and use `t0.desks`. Migrate print overrides to the room configuration.
* Precision runs Falcon observer and WorldCamera, the Falcon and Desk
  detector pipelines and renderers. Include the detector join component,
  launch descriptions and matching optical archives.
* Cinder runs Kinect/Hallway registration, WorldCamera, detector,
  renderer, orbit and TV locator. Pair the agents service template
  with the new state reader and preserve the legacy J1 state file.
* MacBook and offline analysis need the new stop-location reader,
  survey tools and trace converters. Rebuild other ROS installations
  consuming affected types. Station and Falcon image sources, Kodi
  scalar estimates, embedded controllers, traction and RGB logic have
  no coordinate conversion to apply.

Keep a matched previous install, launch overrides, assets and TV state.
Roll back together if registration, TF or tracking fails. Do not mix
old and new type support on one live graph.
