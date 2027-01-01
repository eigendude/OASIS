# Side-view measurements

Use `boxcar_motion CLIP CLEAR_BOARD.jpg NEW.csv` for exposure-ordered
panel displacement. CLIP supplies intrinsics.json, frames.csv and native
JPEGs named by exposure nanoseconds. This simple edge measurement works
best on uncropped panels. Use `motion.flying.BoxcarTracker.sample` for
tracking through partial views. Initialize it with an observed rear x in
the registered image and the nominal exposure period.

Fit `SideView.calibrate` with matching intrinsics and a clear 8×6 corner
print. Register a moved camera against another clear observation before
comparing pixels. For tilt use `registered_tilt` and retain the intermediate
anchor. Refit if the print or track moves. Check reprojection residuals
and the physical dimensions in `motion.geometry`. The December 18 Station
survey places the midpoint between the rail tops at J1 about 156.5 mm
from the checkerboard plane along its normal. For local side measurements
we approximate the panel as parallel to the print, two studs closer to
the lens, giving a default depth of 172.5 mm. For a saved registration
use its own `face_mm` with its matching pixel transform.
The print center is the origin. Positive x is right, y up and z toward
the camera. These are local measurements. They give no route distance.

Observation.stamp_ns is the original exposure. Image coordinates use the
registered 640×480 view. Missing landmarks have no position. Keep
front_supported and the tip transfer flags with their measurements.
Tip transfers infer the panel from a calibrated guard offset. Flow requires
successive exposures with distributed texture. After a gap the tracker
starts a new correspondence. Sort archived frames before replay and feed
only distinct, increasing exposures to a live tracker.

In a native L120 departure replay after tilt registration, 30 rear
measurements ran from x479 to x64. The historical endpoints were 479
and 63. The new print fit residual was 0.65 px. This checks consistency
with the previous estimator. It is not absolute displacement ground truth.

## Capture and review

`boxcar_video NEW_CLIP --seconds 20` subscribes to CameraInfo and the
native compressed BGR JPEG topic under `--topic` (default
/oasis/station/sd) and to the stamped `--detections` topic. It needs no
traction node. Use `--reference BOARD.jpg --seed X` to additionally
publish motion JSON with the original stamp. Add `--current-board` and
optionally `--tilted-from` for changed registration. The JPEG subscription
expects a reliable publisher. A calibration change ends the clip.

delivery.csv separates exposure, DDS source and receipt, callback,
decode, tracker completion, return from publish and disk times (Unix ns).
Missing DDS timestamps stay unknown. Transport delay alone does not
invalidate a measurement. Reordered images remain in frames.csv and
duplicates have separate files. Neither updates live motion.

Run `boxcar_video CLIP --verify` to check the closed indexes and JPEG
hashes. Bounded writer overflow, invalid frames and write errors make
the archive incomplete without interrupting publication. With no close
receipt treat a recording as unverified. Callback accounting cannot
guarantee upstream delivery. Check maximum exposure gap and unmatched
detector stamps. Missing or conflicting detector data stays unknown.

Use `experiment_video CLIP NEW.mp4` for SD review or
`experiment_video REPORT CAMERAS NEW.mp4` for existing synchronized.csv
and chapters.csv. Chapter source names select camera subdirectories.
Each chapter supplies title, local_zero_ns and cumulative end_frame
at 15 fps. Match rows by run and camera_ns. Supply a session column
for separate audio. Allow an Arial or DejaVu Sans font for rendering.
Repeated pictures are labeled HELD. Live metadata is matched by exact
exposure and frame ID. Only archives without a detector file support
explicit retrospective `--offline-detection`. It uses OpenCV defaults.

## Visual Cortex boxcar overlay

Precision runs the native `train_renderer` component on the full HD
Falcon rectification. The black margins belong to the calibrated
projection. The observer registers Falcon as soon as its
CameraInfo and `apriltags_full` match by source stamp. MegaPegasus matches the pose to the original
Falcon image by exposure, using native equidistant intrinsics. The
renderer keeps MediaPipe body, face and hands in 2D. It uses the optical frame and a limited age for
these overlays. The Train HUD
reads `/oasis/falcon/hd/train_image/h265`. The original AprilTag and SD
pose views remain independently available.

When a Falcon scene reply lacks a camera fix, the HUD can still verify
the last transform using any two fixed surveyed prints. They must
span at least 240 px. With a pair, every measured corner must agree
within 5 px. The HUD may exclude one inconsistent room print only if
at least three other prints agree within 4 px at every corner.
The excluded print cannot supply the baseline or establish a new label.
A second inconsistent print cancels the fallback immediately.
Evidence expires 750 ms after its exposure.
A single print or a miss cannot renew that deadline. Late detections
can confirm a projection, but only detections from the displayed
exposure supply pixel coordinates.
The HUD still needs a fresh scene reply for the requested exposure and
uses only that reply's boxcar estimate. This display check does not
publish a pose or change the shared camera estimate.

The survey in `oasis_perception_py/config/boxcar.npz` uses millimeters.
Its tag corners are in decoded bottom-left, bottom-right, top-right,
top-left order, measured at the black border. The December 18 survey
fit one shared 151.26 mm edge against a 25 mm checker pitch.
The sealed sources retain the print-based calibration. The tagged
archive stores the original ten prints in [T0](coordinates.md), paired with the
refined registration in `track.npz`. The J1 mounting surface is 9.6 mm
above the tabletop and its rail contact is 19.2 mm high. ID 0 has a numeric label and
the same registration and uncertainty rules as other fixed prints.
The model's origin is the midpoint between the rear axle's two rail
contacts. Its local +X points toward J2, +Y toward Station, and +Z above the rails.

The [Desk webcam](macbook-camera.md) sends 1920 × 1080 HEVC to Precision
on `/oasis/desk/image_raw/h265`. Precision forwards each serialized packet
on `/oasis/desk/hd/image_raw/h265`. Only the relay publishes that suffix.
Precision's HD scaler uses NVDEC for HEVC, joins the native
`desk/camera_info` by stamp and publishes the HD image and calibration
for local processing. A separate CPU process detects the native tags.
Precision matches these tags to HD calibration by exposure stamp and
solves the Desk camera pose in T0. The 720p and SD branches share that
decode.

MegaPegasus uses a separate VAAPI input for Desk (source bit 16).
A valid HD calibration and a T0 pose at the exact image stamp let Desk
search the loop independently, including when the car is parked. A
resolved stripe can start or renew the track. Two consistent exposures
can confirm relocation after loss of the old position. Without
calibration the HUD and pixel detections remain usable. The optical trace
reports `invalid-calibration`. Station still owns its local control camera.

Cinder encodes Hallway color at 1920 by 1080 on
`/oasis/hallway/hd/image_color/h265` using hardware HEVC. Station sends
its original 640 by 480 hardware stream on `/oasis/station/image_raw/h264`
to a single MegaPegasus VAAPI decoder. The checkerboard detector, camera
pose solver and HUD share its local BGR8 images in the component container.
The tracker reads the same images on `/oasis/station/sd/image_raw`.
Station calibration stays on `/oasis/station/image_raw/h264/camera_info`.
The Pi retains its independent watchdog and conductor. Legacy and shadow
observers decode the original stream directly on Precision when enabled.

Use the [camera distribution guide](camera-distribution.md) for live
packet topics, recorder migration and transport checks.

Precision relays `/oasis/falcon/image_raw/h264` unchanged to
`/oasis/falcon/hd/image_raw/h264`. Precision's HD scaler decodes H.264
on one CPU thread. The MegaPegasus tracker independently decodes the
same packets with VAAPI. In relay mode the scaler disables its H.264 publisher
so it cannot feed its own decoder. The scaler takes calibration from
`/oasis/falcon/image_raw/h264/camera_info` and publishes the matching
`/oasis/falcon/hd/camera_info` for the tracker. The Pi encodes H.264
with libx264. On Precision a CPU worker detects tags on the Full
rectification and NVENC encodes the returned HEVC overlay. On MegaPegasus
the low-delay VAAPI paths for Kinect color and Falcon each use one NV12
download and a packed host copy.
The metric Kinect input is lossless 960 by 540 16UC1 in millimetres.
[Registered depth](camera-distribution.md#registered-depth) uses
`/oasis/hallway/qhd/image_depth_rect/metric_qhd_v1` in production and
`/oasis/hallway/qhd/image_depth_rect/compressedDepth` for PNG replay.
Match `/oasis/hallway/qhd/depth_camera_info` by stamp and frame.
Zero is missing. Never infer
metric measurements from the Viridis overlay.

Station matches the image and its calibration to the exact
[`/oasis/station/mount_pose`](camera-localization.md#camera-topics) in T0.
The side and end templates apply to the straight through J1. Each crop uses two pixels per mm in the
red channel. The side spans X from 157 to 1 mm at Y = 16 mm. The end
spans Y from 15 to -15 mm at X = -1 mm. Both sample Z from 118 to 41 mm
with the last edge excluded. Re-register after moving the wall print, the
straight or surveyed tags. Falcon uses the [shared camera pose](camera-localization.md#fixed-falcon-mount)
from the full rectified exposure and the latest eligible gravity reading.
One complete fixed print is sufficient. Each additional fixed print
participates in the same robust fit.

The Falcon AprilTag overlay
maps only the 6 by 6 payload into each measured 8 by 8 black square.
The turquoise stroke is outside the original ink. The OpenCV bitmap
needs a half-turn for the detector's decoded corner order.

### Exterior model

[The mesh generator](../oasis_perception_py/oasis_perception/train/model.py)
uses the four December 18 reference views. The 20 by 4 stud body spans
X = −1 to 159 mm. The deck has 24 by 6 studs. The two double doors and
lattice fences sit one stud toward the emblem end. The motor wheels sit
under the red grilles. The shorter sprung bogie sits under the large
emblem. The two gray bars face Station (+Y). Four yellow louver panels
and the meter between red and green lenses face the opposite way (−Y).
The roof has 6, 8 and 6 stud sections, with four pipes under a raised
4 by 4 plate and a lifting eye open along Y.

The 8 mm pitch and 3.2 mm plate height set the scale. The deck height
uses the observed lower wall and five plates below it. Axle spacing
beyond the rear contact, couplers, relief, markings and curved profiles
are estimates from the photos. Hidden internals are omitted. The visual
wheel centres are independent of the 160 mm chord used for tracking.

Both renderers take the nearest surface at four samples per pixel.
Check the far lamp at an oblique angle to catch accidental occlusion by
the cabinet. For a mesh-only update, preserve the other scene matrices.
The [model tests](../oasis_perception_py/test/test_boxcar_model.py) compare
the native scene with the Python faces after unit conversion.

### Closed route and visibility

The December 18 route in `config/track.npz` uses the 78 pieces in
`oasis_control.train.track`. Chainage in mm increases from J0 to J78,
which closes at J0. The first straight points along local +X. The
nominal layout has 46 straights, 24 left and 8 right R40 curves. The
return ends at X = −18.193 mm relative to J0, with zero lateral error
and a full 360° turn. Its X displacement in mm is
`(30 − 16) × 128 − 4 × 320 × √2`. Small angle changes at curved
joints close the model while preserving nominal piece lengths.
The [coordinate reference](coordinates.md) distinguishes `joints`
(underside centers in T0), `turn` and `bank` (rigid piece angles),
`deriv` (smoothed XY path slopes) and `along` (nominal chainage).
The calibrated contact curve uses the geometric rail height plus
`contact_residual`. Vehicle RPY follows the 160 mm axle chord in T0.

Use 3.2 mm per plate and 9.6 mm from sleeper underside to rail top.
For the [Station bridge](coordinates.md#station-bridge-t0-20261228-bridge-1)
J77 and J0 through J4 sit on one brick. J5 and J76 sit on one plate.
S2 at J52 raises the following section a plate, S3 at J56 lowers it
and S4 at J68 raises it through J76. The final curve is level.
Depth cannot resolve the individual steps. Their heights come from
the supplied construction details.

The historical `world` matrix mapped the level grid at the J1 contact
into the original print bundle. The current `from_print` takes print
coordinates to T0. `hallway` maps T0 into the reference Cinder optical
frame. `hallway_k` and `hallway_d` describe that 1920 by 1080 camera.
`covariance` holds one 3 by 3 contact covariance per joint on T0 axes
in square mm. The native export also carries cross-joint terms. The survey uses
49 Hallway and 20 Falcon rail centers plus the J1 calibration. Its
Gaussian model conditions joint play and length error on closure and
the projected rails. Absolute uncertainty includes shared registration
and angle errors. Nearby joint errors are correlated.

On December 19 we refined the registration with the same parked car
near J31 in both views. We fit one rear contact, the ends of the roof
and stripe, and visible sections of the near and far rails. The fit
also limited changes at four earlier Hallway positions. It rotates
the route about J1 in the original survey and adjusts the reference Hallway pose.
The joint coordinates, lengths, Station projection and intrinsics stay
fixed. The joint covariances rotate with the route. The paired exposures
and pixel checks are in [the registration test](../oasis_perception_py/test/test_train_renderer.py).
Use additional stops to check the fit. Its residuals at the parked
car alone cannot establish absolute accuracy around the loop.

The observer and camera pose checks exclude
[ID 7](camera-localization.md#paper-below-the-swivel-tv). Its sheet moves
with the TV and cannot provide a fixed baseline with any print.

Cinder's HallwayRegistration component fits the optical pose to rectified
HD AprilTag corners using the shared [camera solver](camera-localization.md#fixed-print-registration).
One sufficiently informative print can establish a pose. Each retained
corner must agree within 3 pixels. A previous optical grid can suppress
subpixel jitter with a covariance allowance for the displacement.
An empty view supplies no confirmation. The scene server expires the
pose after 750 ms.

`config/hallway_corners.json` holds median rectified corners from
84 exposures at the reference mount, in pixel-center coordinates. The
exporter uses the PnP depths to tie the measured rays to the rail fit.
These local projection corrections leave the rail survey unchanged.

### Optical boxcar measurements

MegaPegasus runs `oasis_visualization::TrainTracker` in the perception
container. Precision runs WorldCamera and publishes
`/oasis/falcon/pose`. Cinder supplies `/oasis/hallway/optical_pose`.
The tracker joins native HD camera info and pose at each exposure. Depth
may take a preceding fixed Hallway registration up to 135 ms old. Check
source frames, clocks, original distortion and covariance before fitting.
Production omits the Python observer and two additional camera decodes.
Private comparisons with the older boxcar algorithm consume the same
camera pose. See [passive measurement](boxcar-measurement.md).

Keep `OASIS_BOXCAR_OPTICAL=1` on Precision and MegaPegasus. This selects
the packet relays and keeps a single boxcar publisher. Choose the filter
independently on MegaPegasus with the [startup parameters](optical-smoothing.md#production-selection).
Only the serving history feeds the HUDs. The 2i2 estimator also scores
guarded Falcon previews. An exact match replaces the preview at the same
exposure even when the image has no accepted peak. Only final registrations
can publish a direct observation. Check publisher counts and scene validity
before and after a change.

Each stream has its own worker, up to eight queued inputs and 48 decoded
frames waiting for metadata. A compressed queue overflow resets the
decoder to wait for a keyframe. Metadata caches retain up to 96 stamps.
Station matches a smoothed side template and door detail every 2 mm in
J1 ±256 mm. At an ordinary local maximum, fit a parabola through the
two immediate neighbors and the winning score. The vertex can move
the estimate by at most 1 mm. All three scores must pass, cover the
same usable fraction of the panel and use the same vertical shift.
Keep the measured score and uncertainty. The fit uses one exposure,
so a reversal has no hysteresis.

If the entire sweep misses, only fully projected sides
with raw whole-panel correlation at least 0.50 qualify for a second look.
For each vertical column, divide by its upper quartile (at least one code
value) and clip highlights at one. Do this separately on the image and
reference. This reduces the effect of uneven illumination and reflections
without assuming a room color. Refine the stripe alignment by up to one
pixel within the original search. Require the same 0.70 whole-panel and
0.50 row-centered detail correlations at one offset. Keep an additional
2 mm shared allowance on recovered positions for the one-step displacement
observed under changing light at rest. This is an empirical allowance,
not a bound on position error. Each exposure needs its own registration
and image evidence.

If both passes miss, Station checks whether the stripe slopes relative to
the projected side. Require at least a third of the side and
raw correlations of 0.50 for the panel and 0.25 for door detail. Try
linear rises of ±8 and ±16 pixels across the 52 columns. Refine the
center in two-pixel steps by at most half the rise. Neither end may
leave the original ±20 pixel search. This pass uses only columns visible over
the entire height, enough to span a handle and adjacent panel. It needs
at least a third of all columns, with 0.85 panel and 0.55 detail
correlations at the same alignment. The higher thresholds
limit accidental matches from the extra search. The 16 pixel span
corresponds approximately to a 5% grade across a 320 pixel panel.
Allow 6 mm for the resulting horizontal displacement at 120 mm height
in addition to the usual 2 mm shared scale. This allowance is a model
estimate. A fitted slope does not update the camera or the rail survey.

The calibration assets are the side and end arrays in
`oasis_perception_py/config/boxcar.npz` sampled every sixth and fourth
pixel respectively and stored as 8-bit PGM. The rear wall sits 1 mm
behind the axle. The scalar position always names the rear axle contact
midpoint. The vehicle pose joins it to a front contact 160 mm away in 3D.

At each exposure, independently scan the loop every 12 mm and refine the
top two separated color modes in 2 mm steps. Use projected yellow panels,
the dark stripe, exterior contrast, a bounded vertical image shift and
the Falcon rear template on the bridge. The global scan is independent
of predictions, so a delayed correction can change the association
without changing which pixels were searched. Cache the close camera's
projected sample grid only for an unchanged camera matrix, distortion
and transform. Recompute image scores for every frame. A near-field
Falcon fallback checks for a green cast with at least nine of twelve
stripe columns and dark ends. Reject a partial scan early only when the
remaining columns cannot meet any of the support tests.

Current cameras supply position evidence. Replays can still supply older
tangent LK velocity observations. Use them only when the previous accepted
exposure still matches after rewind. The velocity update retains the
position cross term and receives one quarter of the information weight
because the estimates share pixels.

An optional ROS parameter file selected by `OASIS_BOXCAR_REGISTRATION`
on the tracker host can specify `hallway_registration`. Leave it unset
for uncalibrated installations. The vector starts with the lower and
upper signed chainages relative to J0 and a taper distance, in metres.
Follow with a central fit and one or more sensitivity fits, each a triple
of intercept (m), slope and velocity coefficient (s). The raw Hallway
coordinate z measures s + w(b0 + b1 z + b2 v), using the local coordinate
for the slope and wrapping differences around the loop. Weight w falls
linearly from one at the endpoints to zero a taper distance beyond.
Reject corrections as large as the taper. Use the joint observation
matrix [1, w b2] including at initialization, where the speed prior
induces position-speed covariance. Retain derivative amplification and
the maximum change across sensitivity fits as a shared allowance.
Raw coordinates, source stamps, search, identity tests and freshness
limits stay unchanged. Fit each installation separately. A speed term
estimated from camera overlap cannot establish the exposure time offset.
Recheck any fit after changes to geometry, camera clocks or transport.

Unproject registered optical Z into each chord-aligned body volume.
Measure contiguous support across eight slices, missing rays and foreground
occlusion. Recent occupancy can disambiguate Hallway color or veto a well
sampled empty volume. Test absence over three conditional panel scales
plus the shared projection allowance, limited to ten 12 mm bins on either
side. A more precise camera cannot remove the stripe's own uncertainty.
Use only the narrower registration band for positive corroboration.
A peripheral depth return cannot rescue a weak identity. With 2i2, score changed surfaces and newly valid
returns against the registered background. Coherent shell support over
three exposures can initialize the car. In legacy mode a dense range peak
can continue a previously
identified car after 100 ms without color if consecutive volumes agree
with the motion. Limit this to three seconds since color and 750 ms since
any fix. A volume cannot initialize the car or move it to a different
branch. A range image used for position is removed from color scoring.

### Time-indexed scene

Use an unwrapped position and signed velocity with a variable-interval
linear Kalman filter and full joint covariance. The optical baseline
uses constant velocity with white acceleration noise. The supported Motor 01
profile also uses [observed drive and feeder data](optical-smoothing.md#production-selection)
for prediction. Only optical evidence renews freshness. Reject ambiguous
modes, gate innovations, downweight
large residuals and require repeated evidence for relocation. Drop winding
confidence on reacquisition. Any one registered camera can initialize,
maintain or reacquire a track. Station's surveyed search stays local to
J1 ±256 mm. The close view often has a smaller conditional scale because
of the resolved panel area. The same motion and expiry gates apply to
all cameras. The local match scale describes repeatable image detail.
The registration allowance also covers effects that persist when the
same camera measures the same contact again. A steady side match can
therefore have a large absolute uncertainty and resolve small changes.

For a new view, use both registration variances in the gain until
another view establishes a more precise local reference. A reference
requires two consecutive accepted nonfragment matches no more than
135 ms apart, allowing one skipped 15 Hz exposure. Its last fix
must still be within 100 ms of the incoming
exposure, with smaller conditional variance. Keep this reference when
its marginal variance (including registration) exceeds the incoming
marginal variance by at most one incoming conditional variance. This
margin prevents switching on nearly tied registration estimates.
A miss breaks the run. Recompute
support on rewind and clear it on relocation.

Against such a reference, include both registration variances in the
denominator of the correction gain. Use only the conditional predicted
covariance in the numerator. This keeps a shared alignment allowance
from driving a displacement when a coarse match returns. Carry the
relative spread into velocity variance and propagate the shared position
envelope with the applied gain. Otherwise, repeat observations from a
recent contributor use conditional noise. Camera identity gives no
priority. The association tests and raw measurement variances are
unchanged.

Report projection allowances separately in evidence. Their influence
uses a weighted sum of scales under perfect correlation. The marginal
position includes this allowance. Search, dynamics and mounting scales are
conditional models. Residual clock, alignment and geometry systematics
preclude treating the bands as calibrated absolute accuracy.

Direct `/oasis/boxcar/observation` uses exposure time. Source bits are 1
for Station, 2 for Hallway color, 4 for Falcon, 8 for registered Hallway
depth and 16 for Desk. A negative velocity variance means no measured flow.
The filtered `/oasis/boxcar/track` predicts to publication time. The status string
on `/oasis/boxcar/optical/status` gives query ns, recent (within 100 ms),
predicted or lost, last observation ns and contributor bits. Lost suppresses
the dynamic outputs. Inspect age even when a track is valid.

The optional whitespace-delimited `/oasis/boxcar/optical/evidence` records
exposure ns, source, receipt, decode, completion and emission ns, candidate
count, two sets of position, local scale, score, shared scale and support,
then flow start ns, velocity, scale, inliers, selected index (−1 for none),
innovation, innovation variance, depth ns, occupancy, used flow start ns,
winding confidence, feature or rejection, metadata-ready ns, backlog, subtracted registration term (m) and shared
sensitivity allowance (m). Earlier rows end at backlog.
Lengths are metres, speed is m/s and time stamps use ROS time. A missing
stamp is zero. Evidence at insertion records the decision made then.
Later arrivals may revise historical associations.

A client of `/oasis/scene_at` sends an `oasis_msgs/srv/SceneAt`
request with `exposure.stamp` set to the image's source time on the
shared ROS clock. Copy the image header into `exposure`. The reply
uses the requested stamp and `T0` coordinates, except for the
explicit `boxcar_j1` pose and scalar track state. Check `hallway_valid`,
`falcon_valid` and `boxcar_valid` before reading dynamic poses. The respective
observation headers report the last contributing observation. Fixed
camera, checkerboard, J1 and tag poses include marginal covariances.
The [room map](room.md) determines the current list. Look up tags by
family and ID and check `initialized`. The `tag_pose_covariance` array
retains conditional cross terms in reply order. Angular
and mounting floors are approximate. The camera model interpolates
bracketing observations over short gaps and holds the last registration
with growing uncertainty for up to 750 ms.

A Python ROS node can create the client once and issue an asynchronous
request on each image. Keep the executor free to deliver replies.

```python
from oasis_msgs.srv import SceneAt

client = node.create_client(SceneAt, "/oasis/scene_at")

def on_image(image):
    if client.service_is_ready():
        request = SceneAt.Request(exposure=image.header)
        client.call_async(request).add_done_callback(on_scene)

def on_scene(future):
    scene = future.result()
    if scene.header.frame_id == "T0" and scene.boxcar_valid and scene.falcon_valid:
        render_matching_frame(scene.header.stamp, scene)
```

Keep the frame queue bounded and discard late replies once the associated
frame expires. A fixed camera only needs `boxcar_valid` to draw the car.
For a forecast, set `exposure.stamp` to the desired future ROS time.
The reply stamp denotes that query time, while `boxcar_observation.stamp`
preserves the exact accepted measurement time.

Subscribe once to `/oasis/track/survey` with reliable, transient-local QoS
and depth 1 to receive `oasis_msgs/msg/TrackSurvey`, even after startup.
The static survey is separate from the per-frame reply. Joint index 0
through 78 gives distance in metres from J0, its underside `center`,
outgoing mounting `orientation`, registered `running_center` and plan
derivative in T0. The row-major 237 by 237 `center_covariance` in m²
includes shared registration and seam terms. Use the inverse J1 pose
for local measurements. J78 closes at J0.

The server orders at most 474 events by exposure and then source bit
within a three-second lag. Ignore duplicates and expired events. Restore
the previous checkpoint on insertion and replay associations and flow
eligibility through the present. A backwards clock jump clears the
history and decoder queues. Live TF stamps must continue to increase.
Queries are causal in exposure time and include corrections received by
the service call. A query cannot advance the live filter. Stop predicting
after 750 ms or at a combined position scale above 360 mm. These are
visualization limits. Station keeps its own local control and stop checks.

Precision, Cinder and MegaPegasus query the scene from native image
workers with a 40 ms deadline. At each valid Desk registration the
tracker can also publish the causal boxcar pose and covariance for
that exposure on `/oasis/desk/boxcar_pose`
(`geometry_msgs/PoseWithCovarianceStamped`, T0). A missing or expired
estimate yields no snapshot. The Desk renderer prefers the later scene
reply, which may include further corrections. Only a timeout allows the
earlier snapshot, with valid pose, covariance and exact T0 stamp. An
explicit loss or mismatched reply leaves the car hidden. The renderer
requires calibration at the image stamp and normally uses the exact
Desk pose. For display only, recheck the previous projection against
the current fixed prints. At least three prints and a strict majority
must pass. Require a 240 px span, every corner within 3 px and print
centres within 0.75 px of their original locations. Prefer a fresh
projection with stronger support. A missing pose can only be covered
within 135 ms of an independent solution. A held projection cannot
renew itself. If the detector packet is absent, verify the original
print patches directly on the unpainted image. Three widely separated
high-contrast matches and a strict majority must peak at zero shift
with normalized correlation at least 0.95. Explicit empty detections,
calibration changes, time reversal or loss of support invalidate it. This changes neither the published
Desk measurements nor the boxcar estimate.

Hallway projects three
[Fredrik desks](../oasis_visualization/models/README.md) into the
registered depth image. Hallway and Falcon draw four yellow
[girder bridges](../oasis_visualization/models/README.md#girder-bridges)
under the rails and railroad ties, including in the Hallway orbit.
The brighter car uses an opaque turquoise rim formed by
a four-pixel dilation of its silhouette. Rail centers are 40 mm apart in
the survey. A missing tag is reprojected with the camera pose for that
exposure.

The [9V straight](https://library.ldraw.org/parts/33516) and
[R40 curve](https://library.ldraw.org/parts/33517) each have a single
stud row at either end and three 16 × 64 mm ties at the quarter
points. On a straight these centers are 32, 64 and 96 mm from the joint.
On a curve they follow the local tangent at each quarter of the arc.
The adjacent end rows form a full railroad tie at each joint. An amber
line marks each seam, once at J0 where J78 closes. It spans 2 or 3 pixels
beneath the continuous conductive rails.
Tie tops sit two plates (6.4 mm) below the rail tops.

Cinder compares each rendered surface with registered 16-bit depth in
millimetres from the same optical frame and exposure as Viridis. A return
more than 90 mm closer than the projected optical Z hides that pixel on
the rails, ties, boxcar and rim. Each car pixel uses the nearest of
its four mesh samples. The rim inherits depth from the silhouette.

For each print, the renderer interpolates inverse optical depth from the
four surveyed corners or the TV-relative corners for ID 7. This clips both detected and reprojected tag cells
and outlines, plus the checkerboard, colored rows and corner dots.
In the live view each upright tag label uses the optical depth of the
nearest corner. Extending the print plane across a screen-facing label
can put part of the text behind the wall at grazing angles. During the
[orbit](../oasis_visualization/models/README.md#hallway-orbit), visible
prints get their labels in the destination view.
Before camera registration, a detected tag's 151.26 mm square provides a
depth estimate for clipping only. To accommodate the measured difference
between the wall and survey near ID 8 and the checkerboard, the margin
for prints grows linearly from 90 mm at 3.2 m to 250 mm at 4 m and
stays within those limits.

If the metric packet is missing, the renderer reads the upper depth bound
of each exact Viridis color in that same frame before drawing people.
Black, saturated and unrecognized colors provide no depth. Unknown pixels
leave the projected track, car and prints visible. Hallway panel scoring
also uses a bright wall sample above J1 to compensate for colored lighting
when that patch is sufficiently neutral.

### Tabletop color

Hallway pairs the depth exposure with the closest rectified HD color
image in the same optical frame within 34 ms, half a color interval.
Without a match it keeps the Viridis composite. The renderer unprojects
each valid depth sample and tests it in each mapped desk frame. Points
inside a tabletop footprint more than 12 mm above its plane qualify.
The conservative depth cutoff is Y = 140 mm in T0, 40 mm behind the
rail center. Points at or behind it stay in Viridis. To exclude the overhead display,
each connected group on the 8 px grid needs a sample within 25 cm of a
desktop. Taller objects can extend above its projected outline.

A black depth pixel takes the classification of the nearest valid sample
within 10 HD pixels. Equal distances favor the nearer optical depth.
Fills never become measurements. The renderer copies the original color
at the selected pixel, including black, before drawing the track and
other overlays. Large gaps without measurements retain the base image.

### Train camera images

The Desk and Station renderers read the decoded `image_raw` at
`desk/hd` and `station/sd`. They draw detections at native pixel positions
and project the scene through the matching lens. Neither renderer waits
for a rectified image or its calibration. Rectified topics remain available
to other readers. Falcon uses `hd/image_rect_full` with matching Full
detections for its fisheye view.

### Station inset

Station projects the wall print, rails and boxcar through the same
[calibrated mount](camera-localization.md#camera-topics) at the exact
exposure. A partial board can establish the mount on its own. A visible
rail adds a constraint at train depth. The camera solver uses both
running surfaces when they agree. There is no second correction during
drawing. A stationary mount keeps its alignment when the car covers
one or both rails and the board still agrees.

If the board drops out, a compatible rail can support a display-only
hold for up to 135 ms from the last independent fit. The optical tracker
requires a measured mount. At the usual 67 ms draw time the renderer
can wait up to 34 ms longer for this exposure's pose and detector result.
The wait ends when they arrive or the next frame is due.

If both packets are missing, the detector may have skipped this image
during a burst. The renderer can check a measured mount up to 67 ms
old against the partial print in the current raw pixels. It requires
the usual corner count, span, phase, rigid fit and majority agreement
within 2 px. This check uses no predicted pose or future sample, adds
no corner marks and never updates the camera or tracker. An explicit
detector result always takes precedence. Without verified support the
renderer omits world projections. A separate observer can still locate the
body in the raw image. It checks stripe edges, side and roof support at
the displayed exposure. This path never updates the tracker or authorizes
a measurement.

Only the Station RGB view uses these outline states. Solid green
(`#00E676`) requires a direct sighting, consistent projection, measured
mount and rail support, and a valid same-exposure Station observation in
the scene. Solid yellow (`#FFD600`) marks an image sighting lacking a
confirmed physical position. A current image match to a prior sighting
can draw dashed orange (`#FF9100`) with age for at most 135 ms from
the direct sighting. It cannot extend that deadline. Solid red (`#FF3B30`) marks a
direct sighting in conflict with the projection or registration. Explicit
absence, expiration and insufficient image evidence draw nothing.

An overlapping projected mesh preserves the usual outline. Otherwise
the observer outlines the visible body approximately. It cannot infer
hidden wheels, couplers or motor identity. Other views retain turquoise.

The nominal Station pose in the static scene describes the original survey.
The inset defaults to `/oasis/station/sd/train_image`. Select the Station
inset to toggle Kodi's `OasisStationMono` and view the original
`/oasis/station/sd/checkerboard_image`. Station runs no tag or human pose
inference. The 9 by 7 print has 25 mm squares and a surveyed pose in T0.
Falcon projects its surveyed `T0` pose. Hallway applies the
same registration as the wall tags. Both use the optical pose at exposure.

All three views draw the print behind the track and car. Only Station
detects the checkerboard. A full 8 by 6 observation draws six independent
colored rows on the matching Station exposure. Each point is a rendered
black and white corner aligned with the adjacent squares. At full size
in the Station RGB inset, the checker has a 7 px radius. A 4 px ring of
row color extends to an 11 px outer radius. The smallest projections use
a 2 by 2 checker so that each square still has one pixel.
The other views take the latest Station result at or before their exposure.
For display, they undistort all 48 Station corners and fit a homography
from the printed grid to those rays. Each intersection must reproject
within 2 px of its original distorted pixel. The inverse mapping places
the measured corners on the print for projection into the viewing camera.
This uses no rigid Station pose or raw-image refinement. Falcon
accepts results up to 150 ms old. Hallway holds a result for up to two
seconds across transport gaps because its depth frames often arrive before
Station video decodes. A newer miss clears the colors immediately in both
views. The grid remains visible when the marks expire.
Rendering never feeds the park detector.

MegaPegasus publishes a `T0` PoseStamped on `/oasis/boxcar/pose`, TF
from `T0` to `J1` and `boxcar/base_link`, and a J1-relative pose with
covariance on `/oasis/boxcar/j1/pose`. `/oasis/boxcar/track` carries
the predicted distance, speed and covariance. The HUD adapters
`/oasis/boxcar/ahrs/imu` and `/oasis/boxcar/ahrs/forward_twist`
use Kodi's base_link body label. RPY is relative to T0. It reflects
the modeled axle chord and grade. There is no physical boxcar IMU.

To regenerate the versioned scene, run
`python3 -m oasis_perception.train.export_scene` with the perception
config directory, December 18 survey root and destination
`oasis_visualization/config/train.yml.gz`. The exporter converts
millimeters to meters and rotates survey covariances onto T0 axes.
The native loader checks the format, frame, wall datum and underside convention.

### Falcon panel support and transport latency

Desk, Hallway and Falcon use the same panel checks in `OpticalHistory::Step`.
An isolated stripe needs a score of at least 0.72 and eight of twelve
projected columns. Weaker matches need nearby recent evidence or measured
occupancy. Only a full match can anchor [partial panels](optical-smoothing.md).
Eight columns require at least two in each half. A roughly half-visible
panel can otherwise follow the motion of a different part of the car.

Above 65 px projected width, cap ordinary and warm yellow support by
the longest continuous run with both yellow bands and a dark stripe.
Check the green channel at 68 and 108 mm above the rail against the
stripe minimum. The step must reach the positive inner contrast clipped
to 4–12 levels. If neither end sample belongs to the run, count only the
intervals between its sample centers. This prevents isolated edges on
foreground objects from making a central glimpse look like a full side.
Retain the appearance score and location independently of this cap.
Each missing column still contributes to [shared position uncertainty](optical-smoothing.md)
when eight or more columns support the identity. Station uses its own
calibrated side template and door features.

The Session 2E sensitivity study compared six through ten columns on
two development laps, three stationary windows and a Station holdout.
Nine and ten discarded useful oblique views. Keep all scored candidates
and their support for reanalysis. This check can reject real partial
views. It neither calibrates the measurement error nor makes the columns
independent. The separate green-cast detector retains its nine-column test.

Warm light can push both exterior samples into the yellow range. For a
projected panel at least 36 px wide, test unclipped color differences
when the exterior sum exceeds 1.25. In at least nine of twelve columns,
both bands must exceed the samples above the roof and beyond both ends
by 27 levels of min(red, green) minus blue. Require over 12 levels of
green contrast at the stripe in those same columns. These tests identify
a panel in the current image and leave the camera calibration unchanged.

Precision uses the native H.264 parser with one decode thread and CUDA
surfaces. The direct relay retains every compressed packet and source
stamp. Only the full rectified Falcon registration detector enables
`detector.local_search`. A prior supplies search regions for up to nine
intervening images. Re-decode every ID and corner on the current image,
restore full coordinates and reacquire globally on a miss, inconsistent
motion, changed dimensions or a clock gap. Pose still requires metadata
from the identical exposure. Check both tag grids and relay-to-pose
delay after codec, GPU or camera changes.

### Explaining missing observations

Use a local best-effort subscriber on MegaPegasus for
`/oasis/boxcar/optical/v3`. The String topic is opt-in. Each row starts with
a process-local increasing sequence, emission ROS ns and kind. Keep one
process lifetime, ROS clock epoch and configuration per replay. Preserve
the survey, panel templates and registration vector. Check sequence gaps
before replay. A late join without the initializing history cannot certify
an exact reconstruction. The publisher retains 64 rows, and each input
holds at most 64 pending diagnostic rows. Sampling incurs an additional
projection per surveyed joint and serialization of the depth corridor.

- `lens` carries exposure ns, source bit, matched pose ns (zero in older
  fixed Station traces), projected center mask from J0, equidistant flag, K[9],
  D[5], optical-from-T0[16] in metres, pose covariance[36] on T0 axes
  in metres and radians, row major, then `T0`. See [historical conversion](coordinate-migration.md).
  The mask projects the nominal center at
  each joint into the image. Occlusion and identity still require pixels.
  The independent search spans the entire circuit at 12 mm spacing
  (Station from −128 to below +384 mm every 2 mm).
- `drop` carries exposure ns, source bit, receipt ns, decode ns and reason.
  An expired join identifies the last missing or invalid prerequisite.
  Check upstream publishers for malformed messages discarded before
  queuing and transports for losses before receipt.
- `event` carries exposure ns, source bit, receipt, decode, join and worker
  completion ns, backlog, candidate count, two groups of chainage, local
  scale, score, shared scale and support, then flow start ns, speed, speed
  scale, inliers, insertion outcome and rewind distance in ns.
  On successful insertion the next fields give reason, selected index,
  innovation, variance, occupancy, depth ns, registration correction,
  sensitivity, shared allowance, winding flag, pending relocation ns
  and the most recent posterior. The final `strip` marker introduces a
  count of depth cells and runs of length, match, blocked and coverage.
  Expand the runs and insert accepted events including misses in sequence
  order. Let OpticalHistory replay the suffix. SI units apply throughout.
- `query` gives ROS ns, publication decision and the returned state.
  A state is zero if absent, otherwise last contributing exposure ns,
  view mask, position, signed speed and row-major 2×2 covariance. Compute
  age at query time. Publication intent does not prove DDS receipt.
  On `clock-reset` clear the filter and all camera histories.

On Precision subscribe to the full-resolution tag node's private
`~/search_v2` for exposure ns, path, retained region count and raw
detections. A remembered region carries no geometry into the output.
Partial searches may miss a new ID until the periodic full scan.
Explicit tag lists and bundles always scan the full image. WorldCamera
requires at least one complete fixed print per Falcon exposure. The movable
TV print cannot supply a fixed landmark. A weak scene can have normal
packet, decode and search rates without a single camera registration.

## MegaPegasus CPU placement

Use the packaged [185H service drop-in](../oasis_perception_py/config/systemd/oceanplatform-185h.conf)
only on `oceanplatform` after verifying the CPU map. Check
`/sys/devices/cpu_core/cpus` for 0–11 and `/sys/devices/cpu_atom/cpus`
for 12–21. The eight cores at 12–19 must have the higher Atom maximum
frequency (3.8 GHz here). Recheck after firmware or topology changes.
Keep the other hosts' placement and pool settings.

Install the file under `/etc/systemd/system/oasis_perception.service.d/`
as `80-oceanplatform-185h.conf` during guarded maintenance. Reload systemd
and restart the active perception unit. Verify `EffectiveCPUs`, the child
thread masks, the three OpenCV variables and the actual loaded components.
The profile uses six threads with sleeping waits. Without this profile
the launch default for the unbound MegaPegasus container is three threads.
A smaller pool alone reduced CPU time but left the fastest P-cores under
thermal pressure. Check package counters, registration age, accepted
observations, delayed estimates and HUD cadence over the same interval.
Remove just this drop-in, reload and restart to reverse placement.
