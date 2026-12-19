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
and the physical dimensions in `motion.geometry`. The face plane is
estimated 201 mm toward the camera (185 mm to track center plus two studs).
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

Precision runs `train_renderer` on the full HD Falcon rectification. The
black margins belong to the calibrated projection. The renderer joins
`image_rect_full`, its CameraInfo, `apriltags_full` and the HD MediaPipe
`combined_pose` by original timestamp and optical frame. The Train HUD
reads `/oasis/falcon/hd/train_image/h265`. The original AprilTag and SD
pose views remain independently available.

The survey in `oasis_perception_py/config/boxcar.npz` uses millimeters.
Its tag corners are in decoded bottom-left, bottom-right, top-right,
top-left order, measured at the black border. The December 18 survey
fit one shared 151.26 mm edge against a 25 mm checker pitch. WORLD is
the center of ID 0. World +X points left along its print, +Y out from
its face, +Z up the print. This is a survey convention. Gravity was
not measured. The track transform includes the rigid correction fitted
with the rear wheel at J1 in both cameras. The model's origin is the
midpoint between the rear axle's two rail contacts. Its local +X points
toward J2, +Y toward Station, and +Z above the rails.

Station uses the native 640 by 480 JPEG and matching calibration from
MegaPegasus. Its fixed extrinsic, side and end templates apply to this
mount and straight through J1. Each crop uses two pixels per mm in the
red channel. The side spans X from 157 to 1 mm at Y = 16 mm. The end
spans Y from 15 to -15 mm at X = -1 mm. Both sample Z from 118 to 41 mm
with the last edge excluded. Re-register after moving Station, the
straight or surveyed tags. Falcon solves its pose on each exposure
using WORLD and at least two other surveyed tags. Its AprilTag overlay
maps only the 6 by 6 payload into each measured 8 by 8 black square.
The turquoise stroke is outside the original ink. The OpenCV bitmap
needs a half-turn for the detector's decoded corner order.

### Closed route and visibility

The December 18 route in `config/track.npz` uses the 78 pieces in
`oasis_control.train.track`. Chainage in mm increases from J0 to J78,
which closes at J0. The first straight points along local +X. The
unadjusted layout misses closure by about 18 mm. Small angle changes
at curved joints close the loop, preserving nominal piece lengths.
`joints` holds the local rail contact centers and `along` their
chainages. `deriv` gives the XY slopes for periodic interpolation.
Heights interpolate linearly between joints. The front axle is one
160 mm chord ahead of the rear contact. Pose follows that chord with
zero local bank. Reported world RPY includes the print's tilt.

Use 3.2 mm per plate and an assumed 9.6 mm from track base to running
surface. J0 through J4 have 1, 3, 3, 1 and 0 plates of support. The
baseline tabletop is 19.2 mm below J1. S2 at J52 raises the following
section a plate, S3 at J56 lowers it, and S4 at J68 raises it through
J77. The one-plate J0 support joins the raised return at the seam.
Depth cannot resolve the individual steps. Their heights come from
the supplied construction details.

`world` anchors J1 at the measured rear wheel position and fits the
track orientation to Falcon rail and car landmarks. `hallway` maps
local coordinates into the raw Cinder optical frame. `hallway_k` and
`hallway_d` describe that 1920 by 1080 camera. `covariance` stores
one 3 by 3 world covariance per joint in square mm. The survey uses
49 Hallway and 20 Falcon rail centers plus the J1 calibration. Its
Gaussian model conditions joint play and length error on closure and
the projected rails. Absolute uncertainty includes shared registration
and angle errors. Nearby joint errors are correlated.

Hallway searches the full loop for the upper and lower yellow walls
and the dark stripe. Station independently searches its short straight.
A candidate restricts Falcon's search to the projected body. Falcon
requires a visible stripe and panels or the calibrated end markings.
A bounded residual shift of up to 20 pixels per axis corrects the mesh
overlay for survey error. It does not alter WORLD, the tags or people.
For each view, forward and backward Lucas-Kanade tracks on the body
refine distance along the rails after compensating for camera motion.
A miss clears that camera's observations and optical flow history.

Any two agreeing cameras suffice. Require exposure skew at most 100 ms
and exposure age at most 650 ms. The latest Station or Hallway sample
must be within 333 ms. Weight consistent distances by inverse visual
variance across the loop seam. The attitude filter smooths residual
rotation noise at rest. It resets on loss of consensus, a half-second
gap or travel beyond 2 mm. Use this estimate for visualization only.

The live outputs are `/oasis/boxcar/pose` (PoseStamped, meters, world),
dynamic TF from `world` to `boxcar/base_link` and an orientation-only
Kodi vehicle adapter on `/oasis/boxcar/ahrs/imu`. The adapter flags
acceleration and angular rate absent. All three use Falcon exposure
time, or Station time if Falcon video stops. They stop together on
loss of consensus. TF caches retain past transforms. Check timestamp
freshness on receipt.
