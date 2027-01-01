# Fredrik desk

[The original SolidWorks part](Fredrik%20Desk.SLDPRT) is 248832 bytes.
Its SHA-256 is
`95df133dcc1916cd36cf13ee454d6a80d9e7e76b5c45917d532041f85e7d1c9c`.
The original modification time is 2014-08-26 19:54:49 UTC (1409082889).
Git stores the bytes but discards file modification times. To restore the
timestamp after a fresh checkout, run this in the models directory.

```sh
TZ=UTC touch -t 201408261954.49 'Fredrik Desk.SLDPRT'
```

[The runtime mesh](fredrik_desk.obj) comes from the saved tessellation
of the Default configuration. It includes the rounded edges, underframe,
posts and feet. Only the OBJ is needed in the installed package.

For this part, inflate the zlib data after the 24-byte header in
`Contents/DisplayLists__ZLB`. The 48 face records contain 101 triangle
strips. Each strip-length array has a little-endian uint32 header
`4, 8, 2, count`. The following XYZ and normal arrays have headers
`12, 100, 2, count` and float32 triples. Reverse the first two vertices
of every odd triangle within each strip to preserve outward winding.
Check the cross products against the stored normals. Weld positions at
eight decimal places in metres. Each of the 498 edges belongs to two
oppositely wound triangles (168 vertices, 332 triangles).

The tabletop center is the origin. Map SolidWorks XYZ to T0 axes as
`(-X, Z, Y)` in metres. The desk measures 1.38430 m along the track,
0.720725 m across and 0.7350125 m high. The loader accepts plain
`v x y z` and `f i j k` records with positive one-based indices.

## Shared placement

MegaPegasus publishes [the desk poses](../../docs/camera-localization.md#desk-poses)
on `/oasis/world/desks`. Hallway corners and feet and the rectified Falcon
wall edges constrain the initial placement. The girder ends refine X and
yaw at each gap. The far desk moves 20 mm toward the wall to support the
back guard. All three tops lie at T0 height, 9.6 mm below the J1 underside in the
[rail survey](../../docs/boxcar.md). The two gaps remain open under
the girder bridges.

Both views resolve the nearest mesh surface at each pixel, then look
up reversed Viridis from optical Z in that camera. Hallway keeps a
nonblack Kinect pixel only if the measured depth is positive and more
than 90 mm in front of that surface. With matching rectified color,
Hallway then copies [objects above the desk](../../docs/boxcar.md#tabletop-color)
from the camera, including their original black pixels.
Falcon blends 33% mesh and 67%
rectified camera color once per covered pixel. The board, track, tags,
car and pose strokes are drawn over the result.

### Falcon during occlusion

Falcon normally requires a scene fix or a pair of agreeing fixed
prints within 750 ms. To keep drawing during a longer obstruction
or a scene timeout, the renderer checks the stamped measurements on
`/oasis/falcon/zupt`. Both the original camera observation and the
confirming pair must fall in the same uninterrupted stationary period
as the image. The zero twist alone cannot distinguish motion. The
detector reports stationary variance on all six axes when at rest.

Motion, a sample gap over 135 ms, a clock reset or conflicting prints
end the extension. A single print or the movable TV cannot start it.
ZUPT cannot detect every smooth displacement. Only the local projection
persists. Each image uses new camera pixels and any car must come from
that image’s scene reply.

## Camera models in train views

Each registered view draws the other visible cameras. A virtual Hallway
eye can also see its own Kinect. The [camera layer](../src/train/camera_layer.cpp)
projects all opaque bodies into the destination depth buffer before
tinting the visible parts of each guide. Station and Desk use the raw
image mapping. Offscreen objects are culled and foreground surfaces
retain their depth and identity. Models use metres.

Every view clips the viewing volumes to the room side of
[W0 and W1](../../docs/room.md). The measured room has T0 Y ≥ 0 and
X ≤ 4.420 m. The cut follows the calibrated rays, closes with the usual
translucent tint and stays fixed as the orbit eye moves behind a wall.
Clipping affects only the guides. Camera poses, meshes and calibration
are unchanged.

Each guide also stops at the first Fredrik mesh surface along each
calibrated ray. The [guide clipping code](../src/train/guide_shadows.cpp)
splits the cap and rim at triangle boundaries so an open bridge span
can admit part of the field of view. The viewer independently tests
the fill and strokes against the same desk instances from its own eye.
This hides guides behind posts and undersides even where the Hallway
orbit has no depth sample. Desk and Station use this depth without
painting furniture on the raw image. Each frame keeps its own copy of
the mapped poses. Without a desk map, room and foreground clipping
still apply.

The landmark map carries the inward W1 plane independently of visible
tags. Older maps without this plane still clip at W0. Regenerate any
custom OASIS_LANDMARKS overlay with the new room to include W1.

Assimp loads the supplied small GLBs at startup. Materials use the glTF
linear base color multiplied by the mean vertex color of each triangle
before conversion to display sRGB. Display colors are a flat-shaded
approximation. The kit examples and detailed meshes are unnecessary.

### Desk MacBook Pro

[Desk-Mac14-9.glb](Desk-Mac14-9.glb) contains 7,188 triangles. Its
312.6 × 221.2 mm closed footprint follows the 14-inch M2 Pro kit.
The [hinge solver](../src/train/desk_camera.cpp) replaces the sample
106° opening. Both parts share the hinge axis and origin. The base
stays level in T0 and the panel follows the optical forward direction.
The approximate notch marker is 210.4 mm above the hinge in panel
coordinates. The mint guide keeps all measured optical roll.

The renderer joins `/oasis/desk/pose` and `/oasis/desk/hd/camera_info`
by source stamp. It interpolates mobile poses across gaps under 300 ms
and expires support after 750 ms. A missing calibration hides the guide.
The current full-frame 1920 × 1080 stream reports zero distortion so
its cap is flat. The laptop is independent of the three rail tables.

### LEGO Satellite

Hallway loads [Satellite-MacBookPro14-1.glb](Satellite-MacBookPro14-1.glb)
as a second articulated laptop for the 2017 Intel MacBook Pro. Its 4,138
triangles model a 304.1 × 212.4 mm footprint. The GLB marker estimates
the lens centre at 201.8 mm above the hinge and 0.08 mm forward in the
upright panel. The solver anchors this point to the observed optical
origin. Both the live and orbit views keep the hinge and base level
in T0 while the lid follows the camera's forward axis.

Hallway reads only `/oasis/satellite/pose` and
`/oasis/satellite/hd/camera_info` for this laptop. Precision's
[HD scaler](../../docs/macbook-camera.md#lego-satellite) preserves the
native 1280 × 720 grid and exposure stamp. The cyan guide uses the
unmirrored pixel centres, plumb-bob distortion and full optical rotation
including roll. Its rim lies at optical Z of 0.50 m before clipping.
The current calibration is provisional and for display only.

Each laptop has its own pose history and calibration. Interpolation
uses the earlier source exposure's exact CameraInfo. Missing or invalid
calibration hides that guide alone. After 750 ms without pose support
both the laptop and its guide disappear. A queued orbit draw retains
the guides for its exposure across later calibration changes.

### Station Camera Module 2

[Station-CM2.glb](Station-CM2.glb) contains 2,480 triangles. Use the
fixed T0-from-optical survey carried by `SceneAt.station` or the local
survey on a missing reply in a registered view. Its glass is the origin.
The inverse marker flips X and Y exactly once, using the nominal
socket-down registration. The IMX219 survey supplies the raw 640 × 480
lens. The violet guide inverts 32 pixel centers per edge clockwise from
the top left and checks each reprojection within 0.05 px. Its boundary
and principal ray lie at optical Z of 0.50 m. Four rings follow the
nonlinear part of the radial magnification between those constraints.

For display checks, the Hallway annotator publishes the destination
optical pose in T0 on `~/view/pose` and the actual rectified projection
on `~/view/camera_info` when subscribed. The display inputs on
`~/view/desk_pose` and `~/view/falcon_pose` carry that same annotated
exposure stamp. Use the original pose topics for observation times and
uncertainty. These diagnostics never update TF or the camera calibration.

## Millennium Falcon

[The runtime asset](falcon/falcon.yml.gz) is a reduced version of the closed
LEGO Star Wars 75105 vehicle from the supplied Falcon-75105 kit. The GLB
in the kit and the standalone download have the same SHA-256
`20fd9e33e34d485589e88346d729730cbe8586d3ba9df5a57271d8b43e438640`.
Blender's glTF exporter v4.3.47 wrote 263 shared meshes, 32 materials
and 1,293 mesh instances for 1,290 elements. Expanding the hierarchy
gives 1,131,503 triangles.

Dahel and vean supplied the placement references. See the kit's
[credits and individual LDraw attributions](falcon/Credits.txt),
[parts agreement](falcon/CAreadme.txt), [CC BY 2.0](falcon/CAlicense.txt)
and [CC BY 4.0](falcon/CAlicense4.txt). These notices accompany the
installed mesh. The Three.js viewer is separate from the geometry.

### Mount and orientation

The GLB uses metres with +X to port, +Y up and +Z forward. Its gear plane
is at Y = 0. The two mandible tips reach Z = 292.8 mm at X = ±32 mm.
The hose runs across the rear near Z = −164 mm. Stock length, width and
height measure 459.2, 316.8 and 127.415 mm. The HUD uses the original
scale without fitting these dimensions.

The X and Z midpoints of the dorsal turntable base (part 3680) and
top (3679) agree with the nested upper quad laser pivot to within
0.001 mm. The pivot lies just off the nominal origin. The stock
optical center in model XYZ is approximately
`(−0.000132393, 0.127414942, −0.000002023)` m. Only the Y coordinate
comes from the global maximum, currently on the rectangular dish.
A taller off-axis dish changes only the height. A camera mast cannot
raise the optical centre.

[The converter](../src/train/convert_falcon.cpp) composes the closed
hull's node transforms before measuring every referenced triangle vertex.
It stores the mount in the reduced mesh. Keep the upper turntable parts
849 (3679.dat), 850 (3680.dat) and the 07.02 upper quad laser pivot.
Their XZ centres must agree within one micrometre. For a replacement
hull, preserve the turntable axis with a `FalconTopTurret` node. A
missing axis fails conversion. The dorsal hatch hinge is off-axis.

Export the bare ship. The converter skips camera, mast, FOV, frustum
and view polygon nodes with their children. Mark any other attachments
with the glTF node extra `excludeFromHull: true`. Prefix helpers with
`Debug`, `Helper`, `Studio` or `Nonphysical`. Reconvert after a hull
change to recalculate height without source changes.

[The separate Camera Module 3 Wide](Falcon-CM3-Wide.glb) comes from
the Falcon-CM3-Wide kit. Its 2,722 triangles include the 25 mm board,
autofocus carrier and rear CSI socket. The supplied `FalconCameraOptical`
marker at the front glass maps optical right, down and forward into
the module with a half turn around +Z. Both module and hull use this
same optical pose. The nominal mounting height places the rear socket
partly inside the stock upper gun hardware (parts 855 and 856). This
is a virtual registration. No lift, physical mast estimate or additional
IMU correction is applied.

### Rebuild the mesh

Ordinary builds install the checked-in mesh. To convert an updated GLB,
use the repository's OASIS environment with Assimp installed for this
offline step (tested with 6.0.6). Run from the repository root with
`glb` set to the input file's absolute path.

```sh
model="$PWD/oasis_visualization/models/falcon/falcon.yml.gz"
source oasis_tooling/scripts/env_oasis.sh
set +u
source "$OASIS_DEPENDS_INSTALL_DIRECTORY/setup.bash"
cd "$OASIS_DIRECTORY"
colcon build --merge-install --packages-select oasis_visualization \
  --cmake-args -DBUILD_TESTING=ON -DBUILD_FALCON_CONVERTER=ON
build/oasis_visualization/convert_falcon "$glb" "$model"
colcon build --merge-install --packages-select oasis_visualization
colcon test --merge-install --packages-select oasis_visualization
colcon test-result --verbose
```

The converter maps linear glTF base colors to sRGB, clusters vertices
at 2.5 and 0.75 mm, and keeps triangles visible from 26 orthographic
directions at half the cluster spacing. The resulting levels have
52,831 and 218,954 triangles. Each stores indexed metre positions and
RGB face colors in compressed OpenCV FileStorage. This approximation
can omit tiny recessed surfaces. The HUD treats plastic as opaque,
including the canopy and engine hose.

### Drawing the ship

All other train views load the [model](../src/train/camera_model.cpp).
`SceneAt` supplies T0 from Falcon optical at the image exposure. The
renderer requires a valid pose and a supporting observation no more
than 750 ms old. If a Hallway scene query
times out, the HUD uses the tracker’s own `/oasis/falcon/pose`
input only while the last positive scene observation is still valid.
The optical sample must be at least as new as that observation and
no more than 135 ms before the exposure. An explicit invalid reply
disables the fallback. Neither a timeout nor a local sample can renew
the scene confirmation.
For a GLB point `p` and the computed mount `a`, flip port and up to
obtain optical right and down, keeping forward along the mandibles.

```text
p_optical = diag(−1, −1, 1) × (p − a)
p_T0 = T0_from_Falcon_optical × p_optical
```

The two sign changes preserve handedness. The full measured pitch,
roll and yaw apply to the hull, module and amber guide together.
The HUD maps the separate module into T0 by composing the measured
pose with the inverse optical marker. The guide starts at that same
lens centre. The turret offset enters only the hull transform.

### IMX708 Wide coverage

The HD relay supplies native `/oasis/falcon/hd/camera_info` from
the [2304 × 1296 sensor mode](../../oasis_drivers_py/config/camera_info/imx708_wide__base_axi_pcie_120000_rp1_i2c_80000_imx708_1a_1920x1080_2304x1296_BGGR_PISP_COMP1_RAW.yaml).
[CameraGuide](../src/train/camera_guide.cpp) samples 64 pixel centres per
edge of the 1920 × 1080 raw perimeter clockwise, including each corner
once. Invert the four-coefficient equidistant mapping. Check the raw
round trip to within 1/32 pixel, rotate each ray into the Full optical
frame once and intersect it with Z = 0.50 m. A fan of triangles joins
this curved outline to the optical axis. Its span is 1390.45 × 779.86 mm
at this display depth. The principal sections span 102.596° horizontally
and 67.263° vertically. Full rectification adds unused border pixels,
so its rectangular canvas would overstate physical coverage.

Cache the guide by raw intrinsics, distortion and rectification.
Missing initial calibration or an invalid update suppresses the guide
while leaving the model visible. The destination lens sets only the
projection for that view. Kinect RGB continues to use the rectified HD
rays and native plumb-bob magnification for its curved surface.

The renderer chooses the finer level when a coarse cluster would span
more than two pixels at the model origin. It clips at 50 mm, shades the
plates and resolves four samples per pixel. The live view uses registered
depth and the depth of visible HUD paint. During the orbit the complete
hull goes straight into the destination depth buffer. The nearest guide
face tints each pixel once and the edges test depth independently.
Both leave the underlying depth and boxcar flag intact.

## Hallway Kinect v2

[The procedural model](../src/train/kinect.cpp) appears in the other HUDs and
during the Hallway orbit. The head is 250 × 40 × 64 mm. The RGB optical centre lies 30 mm
from the left end seen from the front. The depth aperture uses the IR
centre from `197714640447/calib_pose.yaml`, about 52.46 mm towards the
Xbox end. These are display dimensions and a measured baseline. Only the
bridge calibration determines the actual image registration.

The live registration supplies the RGB centre and bearing. The head uses
the [exposure-matched downward angle](../../docs/camera-localization.md#downward-tilt)
or the registered pitch if the angle is missing, stale or inconsistent.
The microphone grille and foot stay level in T0 under the hinge. The
front panel includes a lit Xbox emblem. Its radius grows from 6.3 mm
up to 16 mm at room scale to keep the cutout readable.

Four rays through the corners of the rectified HD colour image meet
the curved cyan rim around the 0.50 m centre ray. This short guide shows
the angular coverage. It does not specify the usable depth range.
Use the physical intrinsics for these rays even as the orbit lens
widens. The housing writes depth and the translucent guide preserves
the depth and surface identity of objects behind it. The housing and guide
fade in separately as their nearest points move from 5 to 50 cm in front
of the orbit eye. The guide can enter the image before the RGB lens does.

## Girder bridges

Hallway and the Falcon feed of Train HUD use the
[front bridge](../src/train/bridge_model.cpp) at all four crossings.
Two yellow, two-stud-wide girders support the outer rows of the track.
Each is two bricks high and 50 studs long. The raised end guards are
16 studs long and rest eight studs onto the approach side. The upright
bricks have sideways studs. Each end has a pair of transverse 1×8
bricks, 64 mm across like a railroad tie. The pin holes are open.

[Placement](../src/train/bridges.cpp) follows the centerline between
the outer junctions, with local +X pointing toward the middle desk.
The rail tops are 9.6 mm above the girder tops. The stud pitch is 8 mm.

| Run   | Gap beside Station | Gap beside far turn | Junctions from span center in studs |
| ----- | ------------------ | ------------------- | ----------------------------------- |
| Front | J63 through J60    | J45 through J48     | −24, −8, +8, +24                    |
| Back  | J7 through J9      | J23 through J21     | −16, 0, +16                         |

On the front run each outer seam sits between the two end studs. On
the back run each end pair straddles the midpoint of a straight.
The front spans leave about 7.6 mm more room between them than the
back spans. Extend the plain ends facing the middle desk by 4 mm each
on the front run. The junctions and the stud grid stay fixed.
The [fit test](../test/train/test_bridges.cpp) measures the clearance
at both edges of each 64 mm bearing against the three rotated desktops.
With the default map the eight gaps measure 2.12 to 3.95 mm in plan.

For a registered view the renderer tests bridge depth against the desks
and any foreground return. It uses the visible bridge depth to hide rail
strokes behind the near guard. During the Hallway orbit the renderer
projects all four meshes directly into the moving camera's depth buffer
so the far sides appear even when the Kinect cannot see them.

## Hallway orbit

With Cinder's annotated HUD open, the camera makes a 16-second turn
and pauses at the live Kinect for three seconds. By default,
`follow_boxcar` is `yes`, so the boxcar sets the pace during forward
travel. Set it to `no` to keep the timed rotation even while the train
moves. Both modes still draw the boxcar when its pose is valid.

Switch modes live in Cinder's perception environment. The first command
selects general rotation and the second restores tracking.

```sh
ros2 param set /oasis/hallway/hd/image_annotator follow_boxcar no
ros2 param set /oasis/hallway/hd/image_annotator follow_boxcar yes
```

The setting lasts until the renderer restarts. Disabling tracking clears
any active lock. With tracking enabled, an idle turn eases home on
departure. The HUD waits for Station (J1), holds the wall straight and
picks up the car at the far apex (J34) every other lap. Opening mid-lap
waits for Station. Closing the HUD cancels playback even if a recorder
stays connected.

On the two long straights the virtual camera moves up to 12% inside
its usual radius. It keeps the close pass at the Station apex (J74).
Over the last quarter turn the train pulls ahead as the camera eases
off the car and back to the Kinect v2 view. The camera is still moving
when the train rounds J34 again. It settles into the real framing about
five track pieces before J74 and holds until the next pickup.

The same exposure-matched `/oasis/scene_at` answer used to paint the
car supplies its rear distance, speed and observation stamp. The HUD
confirms forward travel over half an axle chord (80 mm) across distinct
observations, so even a slow pass can set the pace. It unwraps distance at
J0 and aims at the middle of the axle chord above the rails. A crossing
between registered frames can start the turn even if a frame was skipped.
A short dropout advances only the camera target along the track.
Corrections change its speed smoothly. A stop, clock reset or more than
one second without compatible evidence releases the lock. The camera
finishes forward and resumes its idle cycle. This path cannot publish
poses, paint a missing train or affect traction.

To request a single timed turn with another reader, or to start a turn
early during a live pause, run this in Cinder's perception environment.

```sh
ros2 service call /oasis/hallway/hd/image_annotator/orbit std_srvs/srv/Trigger '{}'
```

The live view uses the Hallway camera in the scene reply. When that
reply misses the 40 ms deadline, the latest local
`/oasis/hallway/optical_pose` at or before the depth exposure can
supply the camera for 135 ms. An explicit negative still rules out that
ordinary fallback. The annotator also checks fixed prints locally.
A pair acquired at rest can supply the display from the first depth
exposure at or after the pair, even when the scene service has no
camera estimate. Only a valid boxcar estimate for the requested
exposure can draw the car.

### Moving and covering the Kinect

The Hallway HUD assumes the Kinect rests between hand moves. It can
retain its view for as long as the accelerometer stays quiet, even
without any visible tags. It keeps rendering new depth frames. A slow
horizontal swivel or a smooth slide can escape the accelerometer.
This installation assumes there is no such motion while blind.

The annotator checks every causal `/oasis/hallway/imu` sample against
the starting specific force vector in the optical frame. Two consistent
samples establish quiet. Invalid data, a gap over 200 ms or a change
over 0.203 m/s² cancels the hold and interrupts an orbit. Quiet alone
cannot restore a lost view. Acquisition and recovery require a resolved
fit from at least two distinct fixed prints. The swivel TV's ID 7
cannot supply a camera pose.

An agreeing single fixed print can keep a stationary view visible.
Three corners must remain within 0.5 px of their original locations.
A passing object can disturb the fourth, but all four must still lie
within 3 px of their projected locations. One special case counts as
missing ink. If one edge remains fixed and the endpoints of the opposite
edge jump more than 0.5 px to opposite sides of its original line,
the detector may have followed a passing object. The quad must still
be in frame and preserve its winding. A coherent shift cancels the view.
A single print cannot choose a new pose. A resolved pair can update
the camera immediately. Without established quiet, the local
camera lasts at most 135 ms.

This projection exists only in the annotator. It retains the original
visual time and expands the camera uncertainty with age. No estimate
from this path enters registration, scene service history, or train
tracking. The `image_annotator/view/pose` diagnostic follows the rendered
eye, including virtual motion.

### Orbit playback

The renderer requires three desk poses and a usable camera view.
Timed turns use a steady clock and ease into and out of 24 degrees per second.
The eye circles the mean of the three tabletop centers at constant
height. Timed turns also keep a constant radius. The lens widens during
the pass and eases back to the real framing at both ends.

For every camera exposure the renderer composes the live HUD and
reprojects its surfaces into the orbiting view. Depth colors
and objects above and below the desks follow the current Kinect readings.
The desk, track, train and board pixels use the depths that drew
them. The camera path stays fixed for the turn while the scene updates
on every frame. The wall and checkerboard disappear from behind. Areas
hidden from the Kinect have no pixels to show, so gaps can appear at
side and rear angles.

Hallway draws configured AprilTags that project into the view, even
before the first detection of an individual print. The installed survey
supplies the initial corners. Updates from
[`/oasis/world/apriltags`](../../docs/camera-localization.md#map-topics)
and the desk map take effect together at matching T0 revision stamps.
The same rigid map update moves the nominal physical corners and their
Hallway optical corrections together. Only the latter supply camera rays.

During a turn the renderer uses a separate copy for each exposure.
For prints still mounted on W0 it measures the wall around the optical
footprint in the matching rectified HD depth. Four quadrants of a band
6 to 18 pixels outside the ink must agree. The renderer intersects the
calibrated rays with a plane parallel to W0 at the local median offset.
This preserves each source pixel while changing its virtual parallax.
It leaves the depth image, map, optical pose and live pixel filter alone.
The virtual foreground allowance can only shrink, to at most 25 mm
normal to the supported plane. It still uses the tighter optical limit
at grazing angles.

At oblique incidence a slope in the registered wall can place the
neighboring wall in front of its own print. For a resolved lateral drift
exceeding 25 mm over half the measured tile, check the upper and lower
collar fits separately. Only coherent returns within 18 mm of that trend
share the local plane in the temporary display layer. The correction
tapers at the boundary. Holes, existing geometry and distinct foreground
depths keep their original treatment. This is a local display model.
It supplies no calibration or range correction.

Without a valid pose, matching metric depth or adequate support the
renderer keeps the calibrated corners, including prints outside the
Kinect image. Depth recovered from the preview cannot move a print.
The virtual camera clips the pattern against foreground and draws the payload
left to right on both sides. Labels stay upright at a fixed pixel size
and move above or below nearby prints to keep them separate.
[ID 7](../../docs/camera-localization.md#paper-below-the-swivel-tv) follows
the retained TV pose. Its numeral sits below the print when space permits
so that the lower edge of the screen leaves the full digit visible.

The turquoise boxcar outline stays four screen pixels wide. During a
turn, each projected pixel retains the identity of its nearest surface.
The renderer traces the outside of the visible car in that view, skipping
holes between samples and clipping the stroke against nearer objects.
It draws the pose strokes last.

Each person's pose uses the landmarker's hip-relative Z values. Kinect
returns at the shoulders and hips anchor the skeleton in the room.
When those returns are missing the renderer tries other joints, then
uses the optical distance to the center of the desks as an estimate.
Face and hand depths align with the nose and wrists. The renderer
connects projected joints in the new view so the strokes stay intact.

The service changes only the annotated image. Registration, scene queries
and the published camera pose stay in the physical camera frame.

### Train HUD on the TV

On MegaPegasus set `OASIS_TRAIN_HUD_CAPTURE=1` for Wayland GL Kodi.
With TrainHUD.xml active and a subscriber present, Kodi blits the completed
back buffer into a shared 1280 × 720 DMA-BUF. VAAPI converts BGRA to NV12
and encodes HEVC. Only compressed packets cross to the CPU for publishing
on `/oasis/train_hud/screen/h265`. The capture skips busy frames and caps
the rate at 20 fps. There is no software capture fallback.

Cinder subscribes through the H.265 image transport with VAAPI decoding.
The CPU renderer receives BGR pixels and uses the
[TV pose in T0](../../docs/camera-localization.md#swivel-tv) to map them
directly onto the front face. As the eye crosses the screen plane, the
picture narrows to a line and disappears. The opaque back of the case
remains visible from behind, even with a live video feed. The screen
participates in the destination depth test independently of the wall.
The picture disappears after 750 ms without a fresh frame. A saved pose
alone never supplies pixels.

The Hallway renderer loads `Vizio-M501d-A2R.glb` from package share once.
The `VizioScreen` primitive defines the aperture and contributes no pixels.
The loader fits its 1.0944 × 0.6156 m opening to the surveyed display
dimensions (1.107 × 0.6226875 m) and keeps the 44.45 mm case depth.
The active surface is at local Z = 0 with the housing behind it.

Each frame uses the same accepted `/oasis/world/tv` transform and projected
screen mask for the picture and case, including during orbit. Foreground
depth hides both. The housing remains visible if video expires. Without a
pose neither layer is drawn. If the asset fails to load, the HUD warns and
continues with the screen alone.

### Hallway wall print diagnostics

Subscribe to `~/view/wall_prints` on the Hallway annotator with sensor
QoS for one JSON string per rendered virtual view. Match `exposure_ns`
exactly to the annotated image, view pose and view CameraInfo. The first
home frame uses live drawing. The turn diagnostic starts on the first
virtual projection. `seconds` is turn time, `observation_ns` the physical
pose source stamp or zero on launch fallback and `source_from_t0` the
row-major 4 by 4 transform to the RGB optical frame in metres. `metric`
means the renderer received exact registered depth for this image.

Each entry in `prints` gives the family, ID, state and four resolved
`corners_t0_m` in detector order before clipping. State `attached` uses
local W0 depth. State `optical` retains calibrated geometry when a mount
or patch lacks support. States `no_metric` and `no_pose` also retain
calibrated geometry. State `tv` follows the separate TV drawing path.
An `invalid` print has no drawable corners. The `wall_pixels` count is the
number of source depths adjusted in the temporary backing layer. It can
be zero for an attached print on a flat wall. These are display coordinates
only. Keep physical landmarks and their uncertainty on the map topics.
