# Camera localization in T0

MegaPegasus owns the live landmark map in `/oasis/landmark_map`, inside
`/oasis/perception_container_oceanplatform`. Its baseline is
[`train.yml.gz`](../oasis_visualization/config/train.yml.gz), loaded through
the installed `oasis_visualization` package. The [T0 survey](coordinates.md)
places J1 at (0.128, 0.180, 0.0096) m in the historical installation
and (0.128, 0.168, 0.0096) m in the new straight candidate. The
calibrated rail contact is 0.0192 m above the tabletop. The map,
camera poses, Train HUD, track survey and scene all use T0.
The rear wheel may be away from J1 even when the car is parked.

The `/oasis/world/` namespace stays the same. Tag 0 is an ordinary fixed
print. Its measured rotation describes the paper only. Moving or losing
it cannot redefine the axes. Station uses its direct print-to-rail survey,
so the other cameras need no view of the joint.

## Map topics

| ROS topic | Message | Contents |
| --- | --- | --- |
| `/oasis/world/apriltags` | `oasis_msgs/AprilTagMap` | Variable list of keyed prints, sizes, surfaces, reference and validity flags |
| `/oasis/world/checkerboard` | `geometry_msgs/PoseWithCovarianceStamped` | Station print centre, X right and Y up |
| `/oasis/world/desks` | `geometry_msgs/PoseArray` | Three Fredrik tabletop poses in T0, from Station to the far turn |
| `/oasis/world/j1` | `geometry_msgs/PoseWithCovarianceStamped` | J1 underside pose and shared survey alignment covariance in T0 |

Use reliable, transient-local QoS with depth one. Match the revision stamps
before combining topics. The timestamp is publication time. Covariances
are 6 by 6 in XYZ and fixed-axis rotation order, in metres and radians.
Tag poses include the lever arm of the uncertain J1 origin. The tracker
removes this common contribution before propagating pixel and print errors
through the pose fit, then adds it once at the camera centre. It propagates the
conditional 6N by 6N pose covariance in map order, including cross terms among
the accepted prints. Map entries have no current pixel
observation, so their reprojection error is NaN.

### Desk poses

The [Fredrik mesh](../oasis_visualization/models/README.md) has its
origin at the tabletop center. The `t0.desks` double-array parameter on
`/oasis/landmark_map` updates all three poses in one operation. Supply
three groups of six values, each containing XYZ in metres followed by a
Rodrigues rotation vector in radians. The survey defaults are in
[`DESK_SURVEY`](../oasis_visualization/src/ros/landmarks.hpp).
The desk array carries no covariance and does not enter the camera solve.
Both renderers consume the retained array. They leave out the desks until
they have a valid map and a camera pose for the exposure.

### Traffic cones

[Miniature traffic cones](traffic-cones.md) are published on
`/oasis/world/traffic_cones` with source exposures, 3D covariance and
the distinction between triangulated and tabletop positions.

### Swivel TV

Cinder's `tv_location` publishes the latest measured display on
`/oasis/world/tv` as a reliable, transient-local `geometry_msgs/PoseStamped`.
The pose maps the active screen centre into T0, with X right, Y up and Z
toward a viewer facing the screen. Its timestamp is the Falcon exposure.
This movable surface has its own revision. It never enters camera registration
or resets the train tracker.

Set `state_file` to an absolute path in a writable directory. The current
Cinder template uses `~/.local/state/oasis/tv/T0.pose`. When absent, the
explicit `legacy_j1_file` input restores the original `J1.pose` measurement
in T0 with its original stamp. New measurements use the tagged T0 file. A failed locate keeps both.
For an initial measurement or manual override, run `scripts/train/locate-tv`
from the agents checkout with the train stationary and the entire
screen visible to Falcon. This calls `/oasis/world/locate_tv`
(std_srvs/Trigger).

Cinder enables `watch_motion` in the installed unit. Four times per second
it pairs recent registered depth with a Hallway pose within 75 ms. The
motion search reaches 0.783 m from the saved left edge, the chord of
a quarter turn about the centre. The grid fit still allows only 85 mm
of correction. Each candidate strip's front endpoint is compared with
the old edge at the same T0 height to account for mount lean.

In the wide search, scattered depth returns on the screen can extend
to the right of the bezel. Group candidate displacements into overlapping
60 mm squares spaced every 20 mm in T0. Each scanline votes at most
once per square. On each row take the rightmost strip whose best square
has at least two thirds of the peak row count. This keeps the front
edge ahead of a similarly supported strip on the back of the case.

The median horizontal vector includes lateral and range motion. The
watcher requires at least 96 rows within 20 mm of the median spanning
a quarter of the screen height. At least two thirds of the original
candidate rows must agree. Count rows that lost every strip in the
denominator. For that fraction alone, rows within 10 mm across the
sightline can differ by up to 50 mm along it.
This accounts for range drift down a narrow silhouette near the wall.

A change in fixed-print support can shift the estimated Hallway camera
in T0 while the depth silhouette stays still. After a successful grid,
keep the Hallway transform that supported the accepted fit. Map the
observed edge at screen centre height back into optical coordinates,
then through that fixed transform. Compare at matching heights along
the saved edge. This checks both bearing and range, including a move
along one ray. The two checks use the same depth samples.

Require at least 15 mm of displacement both in T0 and relative to that
camera reference. The T0 shift must stay within 8 mm of a fixed sample
for two seconds. A missing fit or a gap over 600 ms resets the dwell
and preserves the reference. The reference lives in memory. On restart,
the first supported edge within 15 mm of the saved pose establishes it.
Until then the T0 test alone can catch a move during downtime.

Automatic surveys need an existing pose, a grid subscriber, a recent
Falcon pose and recent Station traction voltage below 0.1 V in magnitude.
The watcher defers while the train is powered. It cannot detect a turn
that leaves the measured edge stationary. Use the manual command for a
small change, a hidden edge after it comes back into view, or movement
beyond the search radius.

Both paths request the same grid over the Train HUD by publishing
`std_msgs/Bool` on `/oasis/oceanplatform/tv_calibration` during the
nine-second measurement window. The last image control in TrainHUD.xml
expires after two seconds without a refresh. The service clears the grid
when it finishes and backs off automatic retries after a failed survey.
Only a new two-camera fit replaces the pose. The depth displacement
alone never updates the world map.

The grid has ten by six squares, each 150 pixels across, centred on a
1920 by 1080 canvas. The fit assumes a nominal 50-inch 16:9 active area
(1.107 by 0.623 m). A different panel or overscan changes the scale.
At a steep swivel the narrow grid can be lost among background details.
Falcon first searches within one projected panel width of the previous
centre in each direction, then the full image if needed. The previous
pose only guides the search. The fit uses all 45 interior corners in
the original image coordinates and the same-exposure camera pose.
It requires less than 1 px RMS and no corner more than 2 px out. A
dark or displaced patch may prevent a measurement. A uniform shift
of the whole displayed image can still bias the centre height.

Hallway sees the side of the bezel at the panel's left edge. In the
registered depth image the case extends left, behind the screen. For
each scanline the locator starts at the rightmost depth discontinuity
that has a continuous strip of case points running away from Falcon.
It rejects isolated returns and requires support spanning a quarter of
the panel height. Each accepted row contributes one front endpoint.

The median lateral offset locates the side plane. After rejecting
outlying endpoints in 3D, intersect each remaining Hallway ray with
that plane to estimate front offset and lean about the right axis.
When the face turns towards Hallway, a range error changes both the
lateral and front coordinates. Using the ray for lean keeps that
error from imitating tilt. The residual still uses the measured 3D
points, so it includes range scatter. Falcon's swivel and centre
height along the original up axis stay fixed. The service reports the
shift in the original panel axes and the median 3D distance from the
accepted endpoints to the corrected edge. To check alignment, project
the new edge into a fresh Hallway frame and compare its horizontal
position with the front of the side strip across rows. The service
requires two consistent fits before publishing.

### Paper below the swivel TV

ID 7 hangs from tape on the front of the Vizio. Its ink centre is about
319 mm right of the screen centre and 124 mm below the active area.
Hallway transforms [four measured corners](../oasis_visualization/src/train/tv.cpp)
from screen coordinates to T0 for both the live view and the orbit. These
offsets approximate the curl seen in two swivel positions. A new locate
moves the print even if the video feed stops. If the tape moves or the
paper bends further, remeasure the corners against Falcon's screen grid
and the edge of the paper in Hallway colour.

Tag 7 has no initialized static pose in `/oasis/world/apriltags`. Hallway
can draw its dated survey until a TV pose arrives. Falcon draws the print
only on the exposure where it detects the ink. Both cameras exclude it
from pose estimates and confirmation. Use fixed prints when checking
RGB alignment and compare registered depth at several distances before
changing Kinect calibration.

### Updating a moved landmark

Use the [room configuration and mounting guide](room.md) for prints
and their parent objects. The print list is variable length, keyed by
family and ID. Reject legacy unframed launch overrides. For desks only,
the optional ROS parameter file on MegaPegasus is
`~/.config/oasis/landmark_map.yaml`. A `t0.desks` override changes the
mesh poses. Move any desk carrying landmarks through the room hierarchy
so its children move with it.

## Room camera state

MegaPegasus keeps an eight-second camera history in the same component
that answers `/oasis/scene_at`. Use the reliable stream
`/oasis/world/cameras` for individual updates. Query
`/oasis/world/cameras_at` with [CamerasAt](../oasis_room_msgs/srv/CamerasAt.srv)
for all five cameras at one ROS exposure. Each named slot reports
[CameraState](../oasis_room_msgs/msg/CameraState.msg), including
`UNAVAILABLE` when there is no coverage. The response header identifies
the requested time. Each camera header identifies its own source exposure.
Only the current map revision is eligible. A new sensor generation clears
that camera's history. A clock rewind clears the history for all cameras.

The latest packet at or before the request controls the result. A negative
packet ends coverage immediately. A query never advances a visual stamp
or extends the deadline. `MEASURED` and `MOUNT` denote a current fit and
a stabilized Station mount respectively. `STATIONARY` preserves the
original visual observation across an uninterrupted quiet interval.
`PREDICTED` covers a short gap. To accommodate transport delay, a
measured laptop pose can cover 750 ms and a measured Falcon pose
250 ms for display. Other packets cover at most 135 ms. An explicit
miss ends coverage and a stationary pose cannot outlive its IMU support. Covariance includes the original
survey uncertainty and a motion allowance from the last visual support.
Neither a held nor an extrapolated pose enters the optical train estimator.

The legacy scene service uses this same history for Hallway, Falcon
and Station. An empty Station distribution means unavailable. The HUD
can use MP's relayed packets within their coverage on a service timeout.
It never copies a previous train into that response. A negative reply
takes precedence over an older relayed packet. Desk and Satellite models
use the stream with their own calibration at the visual source stamp.

### Station evidence

Station's native optical worker reports wheel contact and a 24-point
check of the onboard grid projection on `/station/optical/contact`.
MegaPegasus joins that record by exact `exposure_ns` in either arrival
order. The camera state retains the original data, calibration, generation,
clocks and receipt time. Duplicate conflicting records mark the check
unknown. A passing check needs median error at most 0.8 px, worst error
at most 2 px and contrast at least 20 intensity levels.

The onboard residuals have no six-axis transform or pose covariance.
They share pixels with the MP fit. A disagreement flags the onboard
calibration and prevents use of a rail-only prediction. It cannot move
a valid checkerboard solution. Unknown evidence also withholds rail-only
predictions. The independent train contact admission rules still apply.

## Camera topics

Cinder runs `/oasis/hallway`. Precision runs `/oasis/falcon`, `/oasis/desk`
and `/oasis/satellite`. MegaPegasus runs `/oasis/station`. Each view has a
`world_camera` component. The exposure clock drives all fits.

| Suffix | Message | Meaning |
| --- | --- | --- |
| `localization` | `oasis_room_msgs/CameraState` | Registration for room queries, including explicit loss and the original visual and inertial times |
| `pose` | `geometry_msgs/PoseWithCovarianceStamped` | T0 from the optical frame |
| `predicted_pose` | `geometry_msgs/PoseWithCovarianceStamped` | Display prediction with a bounded age since the last measurement |
| `mount_pose` | `geometry_msgs/PoseWithCovarianceStamped` | Station only, T0 from the optical frame with the mount held between detected shifts |
| `twist` | `geometry_msgs/TwistWithCovarianceStamped` | Linear m/s and angular rad/s on T0 axes |
| `optical_twist` | `geometry_msgs/TwistWithCovarianceStamped` | Same motion on optical axes, X right, Y down, Z forward |
| `forward_speed` | `std_msgs/Float64` | Signed optical Z speed in m/s. Use `optical_twist.twist.twist.linear.z` for stamps and variance. |

Hallway uses the rectified HD mono detections with the measured per-corner
alignment of the rail survey. Falcon uses the full rectified HD detections.
Both use the fixed-print solver described below.
Station uses the local
distorted 640 × 480 BGR stream and the 25 mm wall grid. The board placement
uses Station's direct rail calibration with a covariance allowance for its
difference from the room survey.

Station pairs each raw exposure with its `checkerboard_detection` by exact
stamp and optical frame. A complete detection locates the upright camera
from the 48 distorted corner coordinates, even after a jump of several
squares. The solver resolves reversed corner order and checks the visible
face and a maximum reprojection error of 2 pixels. The print stays fixed
in T0. Moving the print relative to the track requires updating the map.

If a complete detection fails the fit, image recovery can remeasure
the worst intersection outside the 2 px limit on the matching raw
exposure. Start at the reported pixel, check the checkerboard phase
and allow at most 2 px of adjustment. Refit all 48 corners with the same
residual and visibility checks. If the new fit exposes a second outlier,
repeat once on that distinct intersection. Include the outer
product of the pose change in the covariance. The recovered pose is
partial for mount selection and registration diagnostics. The original
detection and the controller's clearance checks remain unchanged.

On a valid full-board miss, the current mount seeds a search in the current
pixels. Before acquisition the seed comes from the direct survey. This
local search checks the colour phase and requires at least 12 corners
spanning five columns and three rows. If the local search fails, at most
once per second the node looks for the top four full-width rows of inner
corners. It checks for the white margin above all nine squares to reject
a two-row indexing slip. The resulting seed must pass the same local
fit on that exposure. Heavier occlusion may require another full detection.
Full-board visibility and train control are unchanged.

Station's world camera enables `station_image_recovery` by default.
Set it to false to disable recovery. A correctly paired empty result
can also trigger a new search of the raw image after the detector rejects
an outer cell. The result stays invalid. No reported corners enter that
fit. The wider search tries the inner lattice as an indexing seed before
the upper rows, under the same one-second retry limit. The measured
intersections must pass the local fit. With recovery enabled, the seed
and inner-lattice search test consensus on undistorted pixels in the
print plane. This keeps changes in map coordinates out of pixel selection.
If just the bottom row of intersections is hidden, the detector can
miss a four-row pattern within the five visible rows. With recovery
enabled, try five full-width rows before four. Both require the same
white margin and independent corner checks.

When the rigid fit stalls from a held mount, the print-plane path
tries a second initialization on exactly the same intersections.
It composes small pose updates by visual servoing, then repeats the
original fit and covariance calculation in distorted pixels. Every
retained corner must have positive depth and residual at most 2 px.
Both paths use the same displacement limits relative to the mount.

A planar fit can admit a displaced corner near the boxcar roof.
If exactly one intersection misses the rigid pose by more than 2 px,
the print-plane path can exclude that pair and refit once. The remaining
measurements must still meet the count and span requirements and pass
the original 2 px limit in distorted pixels. Include the outer product
of the change from the untrimmed pose in the fit covariance.
This always produces partial pose support. It cannot supply a complete
board or clearance to train control.

Station keeps the independent per-exposure fit in `pose` and uses it
for twist. The HUD and optical tracker share `mount_pose` at the same
stamp. A partial view can fit the wall closely while small changes in
the fitted tilt move the projected rails substantially. Each accepted
exposure tests the fixed mount against the measured inlier corners in
distorted pixels. If more than half miss by over 2 px, that exposure's
fit becomes the new mount immediately. Smaller bumps can also shift
the car between adjacent search cells. Compare at least 12 common
intersections to the same reference. Replace the mount after three
consistent fields with at least 0.5 px RMS displacement. A robust
projective fit needs at least 12 inliers, a strict majority, a minor
axis RMS of at least 10 px and signal at least twice its residual RMS.
Consecutive fields must agree within 0.5 px RMS on the same intersections.
This retains opposing displacements under rotation. A complete detection
replaces a partial reference. Changing the map clears the mount.

After more than 135 ms without independent support, stop predicting
and clear validation, unfinished fits and pending motion checks. Keep the last
calibration as a candidate. On the next measured board, test the
reference and the refined projection against the fresh corners before
using them. This avoids briefly drawing the board-only angle after a
stream gap. A displaced board still triggers reacquisition.

Measure bright ridges with dark shoulders within 14 px of the projected
J0 to J4 running surfaces on the unpainted image. The near and far lines
need support spanning half and a quarter of the frame respectively.
Recompute both lines against the held pose each time. Discard a
conflicting pair. Straight rails give two normal distances over a
span. They cannot identify position along the track. Keep residuals
independent of the wall solution, including during rail movement.

Three consecutive full observations with the same correspondences
propose a rigid refinement from the mean pixels. Every training corner
and every corner of a separate fourth exposure must project within 2 px.
The median error of each exposure must also be at most 0.8 px.
Hold that solution through rail occlusion and support changes. A missed
or partial print discards an unvalidated proposal. A rejected print
also cuts the prediction lease. This display refinement confers no
motion authority and cannot replace the separate controller gates.

Keep the reference covariance. Include the outer products of the
refinement and the current independent fit's displacement from the
aligned pose in T0 (metres and fixed-axis radians). Recompute the latter
each frame. The common origin enters once. Repeated uses of a mount
share its uncertainty. Pixel thresholds and fit weights are heuristic.
Residual survey and image bias can remain even with a steady estimate.

On a valid detector miss with no independent fit, require at least one
compatible rail within 2.5 px to publish a display-only `predicted_pose`
for up to 135 ms from the last measurement. Keep the last covariance and
add the squared angular equivalent of 2.5 px to each angular variance,
doubling the angular allowance by expiry. This is a drift scenario.
The predictor cannot publish `pose`, `mount_pose` or twist.

Station also publishes `alignment` as a space-separated `std_msgs/String`
on demand. Fields are exposure ns, result (`full`, `partial`, `predicted`
or `missing`), last measured ns, last refinement ns (zero if absent),
best rail count sustained for three frames (−1 before convergence),
conflict flag, then fresh near and far residual pairs against the mount.
Each pair gives offset at the principal point in pixels down and slope
in px/px. Unsupported lines use `nan nan`. The separate `registration`
stream describes only independent checkerboard fits.

The optional Station `mount_evidence` string has a space-separated
`v1` record with exposure, callback entry, publication, stream generation
and map revision (ROS ns), local mount revision, pending movement flag,
mode (full, partial, missing, rejected or predicted), matched corner
count, last observed and last validated refinement times (ROS ns),
track SHA-256 or unknown, width, height, row-major K and five distortion
coefficients. The final fields give rail status (insufficient, conflict,
displaced or normal_only), then near and far span endpoints in image X
or nan, followed by the current full-board confirmation flag. The
flag requires an existing validated mount, fresh matching exposure,
no pending displacement and a new 2 px maximum and 0.8 px median check.
A steady display can therefore report a failed check. Both endpoints of both rails must agree within 2 px for
normal_only. Longitudinal and absolute alignment remain unresolved.
Join it to the stamped independent and stabilized
covariances and residual streams by exact exposure. A receiver records
its own receipt time. A missing record, changed generation or previous
refinement stamp cannot confirm a new installation.

For a source with both raw detections, `JointCamera` accepts one full
board and a batch of keyed tags. Use one lens, one survey basis and
the same camera, generation, map revision and exposure. Supply every
canonical map slot including rejected copies. Mark only initialized,
fixed, off-screen references trusted. The solver removes all duplicates,
requires an independent multi-tag solution and checks that each source
predicts the other before a joint raw-pixel fit. Shared survey columns
must have the same order. Covariance is conditional on fixed intrinsics.
This library path has synthetic coverage. Station currently supplies
only a checkerboard. No second source is inferred from an earlier image.

On Precision, the Desk solver joins native `hd/apriltags` and
`hd/camera_info` in `desk_camera_optical_frame` by exact stamp. Both
metadata publishers must offer reliable delivery. The solver uses
reliable readers with the same depth of ten as the exact join. There is
no hold across missing pairs. It undistorts the corners with
the 1080p five-coefficient plumb-bob calibration and fits the mapped prints
on every joined exposure. Blank frames have no visual solution.
A change of supporting prints can still move the fit through unresolved
survey and lens errors.

### Fixed-print registration

WorldCamera, HallwayRegistration and offline Falcon replay use the same
native solver. Source the visualization install before Python replay.
An isolated replay may set `OASIS_TAG_LIBRARY` to the built shared library.
Missing libraries fail explicitly. The map identifies fixed references
by family and ID. A physical placement and its optical correction supply
one corner array. A movable object never supplies a room observation.

Solve both IPPE branches in local sheet coordinates. Check winding, depth,
visible face, room half-spaces, inclination when available, image
residuals and rank. The measured corners retain any survey nonplanarity.
Each new tag pose requires two or more distinct fixed references with
a resolved joint fit. Cinder tests conflicting single prints against
the last registered pair and current mapped geometry. Its
[Hallway localizer](../oasis_visualization/models/README.md#moving-and-covering-the-kinect)
can retain a pair acquired at rest while specific force stays quiet.
Without quiet support its view expires after 135 ms.
A print by itself retains its IPPE modes in
`TagReport`. Count every canonical family and ID before hamming or
corner filtering. Remove every copy of a repeated identity while
retaining independently usable references. A visible TV marker supplies
only an exclusion region derived from its measured offsets to the panel.
It cannot initialize or move a room pose. This mask approximates the
ink plane and cannot detect every reflection or unmarked replay.
A current compatible quad can confirm a recent mount. Add its displacement
outer product and never feed that confirmation back into the mount.

Compare two sets of planar hypotheses with their shared covariance
removed from the difference. A squared innovation above 22.458 for six
coordinates or a failed joint fit withholds the pair. A missing standalone
solution can still contribute all four corners to a joint solve. With
more support check whole-print omissions, competing consensuses and
individual corner residuals. The 3 px Desk and Hallway and 5 px Falcon
per-corner bounds still apply. There is no ID, wall or pixel span gate.

The weighted solver marginalizes survey and lens modes in image space.
A 0.5 px independent corner floor and 0.5 px shared perturbations in
fx, fy, cx and cy are working allowances. Huber weighting reduces the
influence of residuals above 1.5 px. Limit an accepted joint LM seed's
weighted update to one detector floor in image norm. Report a linearized
conditional covariance in metres and radians. Shared columns include
lens modes and follow the tilt update. Uncharacterized model bias,
including wall measurement precision, remains separate.

For tag cameras a blank detection packet can produce `predicted_pose` for
250 ms on fixed mounts or 135 ms on Desk. Expand position and rotation
uncertainty at 0.1 m/s and 0.2 rad/s on fixed cameras and five times
those allowances on Desk. These are motion scenarios. An inconsistent
inclination withdraws the prediction. A changed map or K resets the
mount. Predictions never enter the measured pose stream or renew a
tracking lease.

### Stamped corner history

Each camera has its own causal CameraMount. Run the independent solver
first, including on return from a gap. A singleton may only confirm
an unexpired independent observation. Empty packets, negative evidence,
duplicates and backward time never advance the support clock. Reset on
map, K or distortion change or a new process. Never match by receipt time.

For a stationary mount keep one running corner mean per surveyed sheet.
This compresses repeated pixel factors at a common linearization pose.
The means have length capped at 32 samples on fixed mounts and 16 on
Desk. After saturation each new sample has weight 1/32 or 1/16. Include
a new sheet immediately. Require a second sighting to keep an absent
sheet in the solve. Keep the full detector floor, the common survey
columns and the lens nuisance parameters once. Refit the means jointly.
Move the pose by the same fraction on the local translation and rotation
tangent. Interpolate the two correlated marginal covariances, adding
their between-mode outer product with weight g(1−g) for gain g. This
avoids independent information updates on reused pixels. Gravity
conditions the output once at its original time. It does not recursively
shrink the next visual prior.

Every current inlier must still project within its original gate. A
partially covered sheet can be omitted if a strict majority independently
solves and agrees with the old pose under small centroid innovations.
A centroid beyond the full gate or sustained offsets on two fixes
release the stationary assumption when a majority of matched prints
agree. The two-frame dot product thresholds are (0.5 px)² on Desk
and (0.75 px)² elsewhere. A conflicting gravity sample also releases
the assumption. A fresh solve can reinitialize after a bump. A moved
single print and a camera displacement can be indistinguishable.

Hallway optical registration uses the same policy on its own calibrated
rays. It publishes only a current visual fix to the tracker. The
independent camera shown in T0 keeps its gravity conditioning. Station
continues to use the separate grid path.

### Deadline queries and discovery

Subscribe to the camera's reliable `registration` String and feed
`ExposureHistory::Add` in `src/localization/exposure.hpp` with the
local receipt time in integer ROS ns. Keep one history per camera and
serialize access. `At(exposure, deadline)` searches the last 256 arrivals,
excluding future exposures and arrivals after the deadline. A later
deadline can replace provisional geometry at the same exposure. Check
the optional camera and state on every query.

| State | Meaning |
| --- | --- |
| observed | Independent visual acquisition or reinitialization |
| filtered | Current visual fix with stationary history |
| moving | Current displaced mount, suspend extrapolation |
| confirmed | Current weak quad supports a recent reference within its original lease |
| predicted | Provisional geometry using the original support age |
| ambiguous, unavailable | No usable geometry, withdraw speculative work |

Only the first three advance the independent source time. The measured
topic also carries actual conditional confirmations as before. Never
promote a prediction into a tracker observation. The v1 diagnostic
includes camera, T0 from optical in metres, full fixed-axis covariance
including J1, family/id support, exposure, publication and source ns,
survey stamp, generation start, maximum centroid innovation in pixels,
motion and reset flags. Reject cross-generation history and expire
search and speculative work whenever the producer changes.

The optional sensor-QoS `tag_regions` String carries exposure, support
and generation in ns, grid width and height, then count and repeated
family, id, inclusive left, top, right, bottom, projected sigma in px
and growth in px/s. Coordinates include native Desk distortion. Search
all eligible projected sheets, including missing ones. Apply age growth,
clip to the grid and invalidate on empty updates, movement, changed
calibration or expiry. Retain independent full-image discovery. A
projection is never evidence of detection.

For recorded rays use the create, step and destroy functions in
`src/localization/tag_replay.cpp`. Create a fresh stream for each
camera and survey. Pass rectified pixels in survey slot order with an
explicit validity mask and integer exposure ns. Evaluate subsets with
commit zero before advancing once with the complete packet. Return code
5 means prediction only. The original untimed entry point remains
available for cold reconstructions.

### Desk motion

The Uplift desk has four presets plus continuous travel.
Fit vertical travel by reprojecting the current corners along T0 Z.
A two-sample mean suppresses alternating readout jitter during travel.
If it fails the image tests, try the instantaneous height then the
unconstrained 6DoF solve. Transport the stationary rays and retain the
unconstrained disagreement in the movement uncertainty.
There is no stored pose for a preset. Tilt is visual only. The pose
covariance excludes unresolved webcam lens and presentation-time errors.

A missing pose produces no sample. Twist needs three accepted exposures over
at least 100 ms and fits up to 400 ms of history. A gap above 250 ms resets
the fit. With survey modes, velocity propagates their signed derivatives jointly
and bounds unknown residual correlations by the sample count. The
separate grid path retains its existing independent approximation.
The tracker reads `/oasis/hallway/optical_pose` and `/oasis/falcon/pose` in
`T0`. It rejects poses from the retired `world` frame.

## Downward tilt

The `world_camera` nodes on Cinder and Precision publish
[`oasis_msgs/CameraTilt`](../oasis_msgs/msg/CameraTilt.msg) at
`/oasis/hallway/tilt`, `/oasis/desk/tilt` and `/oasis/falcon/tilt`. Pair the optical header
stamp with the T0 `pose` stamp. Positive `downward_rad` points below
horizontal. For degrees and a one-sigma error, multiply the angle and
`sqrt(variance_rad2)` by 180/π. A camera without enough fixed prints
publishes neither a tilt nor a pose.

The visual fit uses the accepted tag corners to estimate the optical centre.
From that centre a T0 direction maps to a rectified pixel by the rotation
homography H = K R. Fitting unit rays with an orthogonal rotation lets
prints on different walls contribute. The fit contributes one visual
observation. The `visual_rad` and `visual_variance_rad2` fields preserve
that observation before gravity enters the solve.

| Camera | Gravity source | Frame and convention |
| --- | --- | --- |
| Hallway | `/oasis/hallway/imu` | Kinect v2 specific force, right/down/forward in `kinect2_rgb_optical_frame` |
| Falcon | `/oasis/falcon/gravity` | Physical down from the BNO086, forward/left/up in `imu_link`, before AHRS boot leveling |

Build the [accelerometer-capable driver](https://github.com/eigendude/libfreenect2)
before the [Kinect bridge](https://github.com/eigendude/oasis_kinect2).
Build `oasis_msgs` before `oasis_visualization`. Both inputs use sensor-data
QoS. For Hallway, the bridge polls at 10 Hz on demand, reports m/s² and
retains offset, gain, noise and cross-axis uncertainty. Its gyro and
orientation are unavailable. A missing accelerometer leaves the visual fit
available.

For stationary specific force **a** in optical coordinates, depression is
`atan2(-az, hypot(ax, ay))`. The estimator projects the 3×3 covariance
through this angle's Jacobian. It accepts the latest sample at or before
the exposure within 200 ms. It rejects invalid covariance, near-vertical
views, inverted mounts, acceleration outside 0.9–1.1 g, and disagreements
above three combined standard deviations or five degrees. A full pose
correction uses translation/rotation correlations. A correction that moves
any previously supported corner outside the pixel limit is discarded.

The `pose` and `tilt` marginals include common J1 uncertainty once.
The `gravity_header` preserves the input time and frame. A visual-only
result has `gravity_used=false`, a zero gravity stamp and NaN gravity
angle and variance. The [Hallway model](../oasis_visualization/models/README.md#hallway-kinect-v2)
uses this same tilt. The train tracker retains the survey registration
used for projecting live depth and pixels.

### Fixed Falcon mount

Precision's WorldCamera is the single source of `/oasis/falcon/pose`.
It pairs `hd/apriltags_full` with `hd/image_rect_full/camera_info`
at the same exposure in `camera_link`. The tracker, TV registration
and Hallway all use this T0 pose, source stamp and covariance.

Precision consumes the stamped `/oasis/falcon/zupt` decisions in the
localizer. A verified pair and continuous stationary decisions can
bridge an occlusion. A missing sample for more than 135 ms, motion,
contradictory fixed ink or a changed calibration invalidates the hold.

Falcon is stationary. AHRS levels `base_link` at boot, so
`/oasis/falcon/ahrs/gravity` loses the inclination of the camera.
Precision converts the pre-leveling measurement to optical specific
force as (y, z, −x) and rotates its covariance the same way. The gravity
report and gravity-included accelerometer come from the same chip.
Use one report per exposure.

The fixed pitch correction is −5.2587°. The stationary reference on
2026-12-20 paired 172 visual exposures averaging 5.8524° with 286 gravity
samples averaging 11.1111° on the sensor axes. The reference allowance
combines 1.30° visual uncertainty and 0.08/9.558 radians for the gravity
direction in quadrature. Each new measurement adds its own reported
covariance. A single stationary orientation cannot separate sensor bias
from mechanical alignment or establish an independent absolute heading.
Repeated exposures share the mounting and survey errors.

After remounting the camera or IMU, collect a new stationary reference
with at least two widely separated fixed prints. Subtract the mean raw
`atan2(gx, hypot(gy, gz))` from the mean `visual_rad`, check the marginal
errors, and update the reference in
[`world_camera.cpp`](../oasis_visualization/src/nodes/world_camera.cpp).
Keep the reference across normal reboots. To verify it, compare
`gravity_rad` to `visual_rad` at matching exposures and project the
published pose back to the same prints. The maximum supported corner
error is 5 px for Falcon and 3 px for Hallway.

## Hallway GPU selection

Cinder enables the optional OpenCL front end for 4-pixel-aligned images.
It uses an Intel GPU for adaptive thresholding, connected components and
gradient boundaries. CPU grouping, quad fitting, refinement and decoding
follow. The Hallway minimum local contrast is 24 grey levels to limit dark
sensor noise. This can suppress faint prints. A failed GPU setup or dispatch
falls back to the reference CPU detector. Verify the AprilTag activation
line in the perception journal, then compare IDs, Hamming counts and corners
on identical exposures before retuning.

### Correlated survey inputs for registration

The camera fitter accepts optional shared error columns on each print
estimate. Use the same survey revision and column order in every view.
A column is the signed effect of one unit-variance latent perturbation on
the print centre and fixed-axis orientation, in metres and radians.
Transport a surface rotation through its lever arm to each centre first.
The marginal covariance must include these columns. The fit subtracts
their contributions before propagating independent residual errors. It
sums the signed influences and adds each common covariance once. With
shared matrices A and B, the camera cross-covariance is A Bᵀ.

Leave the common origin out when the caller adds it after registration.
WorldCamera computes the symmetric positive semidefinite square root of
the 6N by 6N conditional covariance once per map revision. Select the
six rows for the matched map record. This preserves shared translations,
rotations and their cross terms, even if detection order changes.
Individual camera pose messages preserve only marginal covariance.
Retain the mode basis, map order and revision with research estimates.
