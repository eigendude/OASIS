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
local coordinates into the reference Cinder optical frame. `hallway_k` and
`hallway_d` describe that 1920 by 1080 camera. `covariance` stores
one 3 by 3 world covariance per joint in square mm. The survey uses
49 Hallway and 20 Falcon rail centers plus the J1 calibration. Its
Gaussian model conditions joint play and length error on closure and
the projected rails. Absolute uncertainty includes shared registration
and angle errors. Nearby joint errors are correlated.

On December 19 we refined the registration with the same parked car
near J31 in both views. We fit one rear contact, the ends of the roof
and stripe, and visible sections of the near and far rails. The fit
also limited changes at four earlier Hallway positions. It rotates
the route about J1 in WORLD and adjusts the reference Hallway pose.
The joint coordinates, lengths, Station projection and intrinsics stay
fixed. The joint covariances rotate with the route. The paired exposures
and pixel checks are in [the registration test](../oasis_perception_py/test/test_train_renderer.py).
Use additional stops to check the fit. Its residuals at the parked
car alone cannot establish absolute accuracy around the loop.

Cinder's HallwayRegistration component fits the optical pose to rectified
HD AprilTag corners. It requires two prints spanning at least 240 pixels
or three agreeing prints when more are available. It rejects entire prints
with a corner residual above 3 pixels. The pose is retained for subpixel
changes. If a full fit fails, a strict majority of visible prints must
agree with the last pose within 3 pixels at every corner to confirm it.
One matching print can confirm the mount with doubled standard deviations.
Only a new multi-tag fit can initialize or move it. Empty views supply
no confirmation. The scene server expires the pose after 750 ms.

`config/hallway_corners.json` holds median rectified corners from
84 exposures at the reference mount, in pixel-center coordinates. The
exporter uses the PnP depths to tie the measured rays to the rail fit.
These local projection corrections leave the WORLD survey unchanged.

Precision matches `/oasis/hallway/optical_pose`, raw color and calibration
by exact exposure before using a Hallway observation. When the camera moves
it reprojects the 3D panel samples along the whole 9.91 m loop into the
distorted color grid. The Viridis renderer uses the rectified pinhole grid.
A missing camera fix cannot initiate a new Hallway detection.

Hallway searches the full loop for the upper and lower yellow walls
and the dark stripe. For panels at least 67 px wide that meet the
minimum stripe and color score, a drop in yellow at both ends helps
locate the car under a yellow cast. The best match must still beat
other peaks more than 180 mm away. Station first matches the complete
side near J1 in the red channel. If that fails or reaches the central crop limit, it
projects the side onto the raw image at 2 mm intervals along the surveyed
track, including the curve before J0.

The wider search uses lightly smoothed luma to retain detail in dim or
colored light. At each track position it samples five points across each
visible row to align the side panel vertically within ±20 image pixels at
2 px intervals. For example, the stripe was 4 px high at the right
edge and 4 px low near J1. This correction affects sampling only.
The survey, camera pose and track stay fixed.

Station then scores the visible panel at full search density. It needs
at least one eighth of the panel. A separate check removes the stripes
to verify the grab rails and doors. Ambiguous peaks are rejected. The
estimated standard deviation is 0.7 mm for the central match and 2 mm
divided by the square root of the visible fraction for the wider search.

A candidate restricts Falcon's search to the projected body. Falcon
requires a visible stripe and panels or the calibrated end markings.
For a projected side narrower than 25 px, the confirmation step can
boost color by up to 1.5 times in dim light. The stripe contrast check
always uses the original intensities.
A bounded residual shift of up to 20 pixels per axis corrects the mesh
overlay for survey error. It does not alter WORLD, the tags or people.
For each view, forward and backward Lucas-Kanade tracks on the body
refine distance along the rails after compensating for camera motion.
A miss clears that camera's observations and optical flow history.

A fresh Station side match can start and update the shared track on
its own. Station triggers on its own exposure even while Falcon is live.
The observer and tracker limit a Station-only fix to J1 ±256 mm across
the J0 seam. The visible panel, detail and ambiguity checks still apply.
A purple NoIR image can pass on luma even when its apparent color and
the central red-channel match are poor. A covered checkerboard by itself
provides no position.

Prefer agreeing views when available. Outside Station's view, Hallway
and Falcon must agree. Require exposure skew at most 100 ms and exposure
age at most 650 ms. The latest Station or Hallway sample must be within
333 ms. Weight consistent distances by inverse visual
variance across the loop seam. Date the result at the same weighted
source time. Reused confirmations carry zero new weight. See
[train kinematics](train-kinematics.md) for the recording schema,
timing uncertainty and retrospective reconstruction. Precision publishes
`/oasis/boxcar/observation` with a view mask and an optional optical
velocity. Bits 1, 2 and 4 mean Station, Hallway and Falcon respectively.
Only the accepted views contribute to velocity. A negative velocity
variance means flow was unavailable. `/oasis/falcon/optical_pose`
carries camera registration independently of car detection.

### Time-indexed scene

MegaPegasus runs `oasis_visualization::TrainTracker` in its perception
container. Its Kalman state is unwrapped distance along the loop and
signed speed in SI units. Measurements use the nearest equivalent
distance across the seam. The filter rejects isolated jumps and can
reacquire after two matching observations when the car is moved by hand.
Process uncertainty increases for unknown drive and possible slip.
Station's `conductor_state` supplies signed PWM duty, motor voltage and
supply voltage. The two `power/power_meter_*` topics supply measured
current and watts. The control prior is a provisional acceleration model.
A powered wheel can spin without moving the car. A stopped motor does
not rule out manual movement. No control commands are sent.

A client of `/oasis/scene_at` sends an `oasis_msgs/srv/SceneAt`
request with `exposure.stamp` set to the image's source time on the
shared ROS clock. Copy the image header into `exposure`. The reply
uses the requested stamp and WORLD coordinates, except for the
explicit J1 pose and scalar track state. Check `hallway_valid`,
`falcon_valid` and `boxcar_valid` before reading dynamic poses. The respective
observation headers report the last contributing observation. Fixed
camera, checkerboard, J1 and tag poses include marginal covariances.
The static survey file retains correlated tag-center errors. Angular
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
    if scene.boxcar_valid and scene.falcon_valid:
        render_matching_frame(scene.header.stamp, scene)
```

Keep the frame queue bounded and discard late replies once the associated
frame expires. A fixed camera only needs `boxcar_valid` to draw the car.
For a forecast, set `exposure.stamp` to the desired future ROS time.
The reply stamp denotes that query time, while `boxcar_observation.stamp`
preserves the exact accepted measurement time.
