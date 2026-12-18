# Station camera motion measurements

Use this observer on MegaPegasus to record a short camera sequence. The
separate offline analyzer follows the camera-facing edge of the yellow
reference car. Neither program publishes commands, changes the existing
board detector or grants traction permission. Keep physical observation
and the existing safety checks for any powered trial.

## Capture

Run from the checkout on the image consumer. Station publishes H.264.
MegaPegasus decodes it once and publishes SD camera info and raw BGR
frames locally. Use that stream before any checkerboard overlay or
rectification. The existing camera publisher provides reliable delivery.
On MegaPegasus an incompatible user NumPy can load alongside system
OpenCV. The following shell uses the distribution pair.

```bash
cd ~/Documents/oasis
source ros-ws/oasis-lyrical/install/setup.bash
export PYTHONNOUSERSITE=1
export PYTHONPATH="$PWD/oasis_perception_py:/usr/lib/python3/dist-packages:$PYTHONPATH"
base=$(mktemp -d "$HOME/boxcar-XXXXXXXX")
python3 -m oasis_perception.nodes.boxcar_video "$base/empty" --seconds 5
```

With track power isolated, take the empty clip with all corners visible.
Keep the camera and print fixed. Inspect the empty clip and choose a
sharp calibration frame. Before an authorized test, start a fresh
bounded recording with the same camera settings.

```bash
python3 -m oasis_perception.nodes.boxcar_video "$base/trial" --seconds 30
```

The deadline includes discovery. Each output directory must be new.
The first printed count confirms that a frame has been written. Allow a
few seconds of baseline and record through the stop. To close a longer
recording early, create `$base/trial/stop`. A clip contains JPEG frames
at quality 97, source and callback timestamps in nanoseconds, and the
camera model. At 15 Hz allow roughly 2 MB/s. This camera-only recorder never
opens the microphone.
[Station motor acoustics](train-acoustics.md) covers approved experiments.
Keep the original files and use the source stamps for comparisons.
Check for missing frames before interpreting a transition.

MegaPegasus computes the checkerboard once on each processed SD image.
The recorder saves the best-effort `/oasis/station/checkerboard_detection`
messages in `checkerboard.jsonl` alongside the JPEGs. Use `--detections`
to select a different matching topic. The recorder needs the generated
`oasis_msgs/msg/CheckerboardDetection` interface. A clip can include records
outside the retained image window. Match the exact header stamp to the JPEG
basename in nanoseconds, and check the optical frame and image dimensions
against `intrinsics.json`. Arrival order can differ.

Each success contains inner corners in OpenCV order as alternating x and y
float32 pixels. A valid miss has `found=false` and no coordinates. An invalid
result means processing failed. A missing stamp means no observation is
available for that exposure. The existing Boolean status remains independent
of the recorder and has no exposure stamp.

## Offline measurement

```bash
board=$(find "$base/empty" -name '*.jpg' | sort | head -1)
python3 -m oasis_perception.cli.boxcar_motion_cli \
    "$base/trial" "$board" "$base/motion.csv" --face-mm 201
```

The estimator rectifies a 640 × 480 plumb-bob frame with its camera
matrices. It fits all 8 × 6 inner corners of the 25 mm print with
OpenCV PnP. The horizontal axis points right. For a side parallel to
the print at depth offset d toward the lens, the plane homography is
**P [r₁ r₂ t − d r₃]**, using the rectified 3 × 3 intrinsics from P.
The 185 mm measurement goes to the track center. The visible yellow
side is two studs closer, approximately another 16 mm. The six-stud
base is outside this model. Check print scale, side depth and alignment
with a measured move after a rebuild.

This detector uses the contrast in red and green across the dark stripe.
It searches for the trailing side edge at rectified row 318, with
geometry specific to this camera and car. Check the overlay or verify that
row crosses the intended side when the installation changes. A shifted
camera, hands, glare, a clipped trailing edge or another striped object
can spoil the result. Blank measurements indicate no reliable edge.
Split analysis at missing data or large frame intervals. Never interpret
a missing edge as rest or board clearance.

Subtract median pre-request edge position from later positions. Use an
independent fixed reference and an unpowered stationary clip to check
pixel drift. Travel to the left is negative. Small apparent displacements
near that drift have uncertain physical meaning. Use the native telemetry
clock alongside frame timestamps. Filter delay, meter averaging and
camera timestamp uncertainty limit timing claims.

Run the vision tests with NumPy, pytest and OpenCV available.

```bash
python3 -m pytest -q oasis_perception_py/test/test_boxcar_motion.py
```

## Render a LEGO AI experiment review

For synchronized sound and the interactive spectrogram, include the
[Station session archives](train-acoustics.md) with the report.

Use the 15 fps Phase 2D review layout with OpenCV, NumPy, Pillow, Arial
or DejaVu Sans, and FFmpeg with libx264. The renderer reads the synchronized
experiment export and the original camera clips. It never touches ROS.

```bash
PYTHONPATH="$PWD/oasis_perception_py" python3 -m oasis_perception.cli.experiment_video \
    "$report" "$cameras" "$output.mp4" --seconds 0.5
```

- In `$report/chapters.csv`, give each chapter a `source` directory name,
  `title`, cumulative exclusive `end_frame` and `local_zero_ns` for its first
  output tick. The clip lives under `$cameras/<source>/`. Optional fields
  include `heading`, `label`, `phase`, `state`, `note`, `compare_edges` and
  `edge_row`. Set `crop` to four space-separated integers for left, top,
  width and height in rectified pixels. Use a 4:3 crop to fill the panel
  without stretching the scene.
- In `$report/synchronized.csv`, use one row per retained exposure in order.
  Match `run` to `source` and use the integer JPEG timestamp as `camera_ns`.
  The review can show `relative_s`, `requested_v`, `measured_v`, `station_mA`,
  `far_mA`, `shift_right_mm`, `edge_px`, `original_edge_px`, fractional
  `duty` and `state`. Leave unavailable readings blank.
- The renderer looks up the selected JPEG's exact detection before applying
  rectification, cropping and resizing. The last visible frames before loss
  and the first visible frames after recovery show the ordered grid. Loss
  gets a text label. Each window lasts up to `--seconds` in camera time.
  Zero disables event artwork. The grid and loss label fade in and out
  without blending camera frames. The review requires three consecutive
  exposures in the same state on each side of a change. Shorter runs show
  as unstable and never supply corners. Missing samples, detector errors
  and gaps over 200 ms break the sequence. These rules affect playback only.
- When the review holds a picture for more than 125 ms, **HELD** identifies
  the frozen picture and its readings. Checkerboard artwork stops until a
  fresh picture arrives. In comparison chapters, each edge row counts the
  exposures tracked over the chapter, excluding repeated playback frames.
  The CSV retains every original per-frame reading.

For historical clips only, append `--offline-detection`. The renderer
labels this mode on screen and refuses to replace an existing detection
file. It runs the SB detector on the original JPEG before brightness or
geometry changes. The optional historical `visible` column appears as
**Live log**. That Boolean lacks an exposure timestamp and never supplies
corners or determines when to draw them.

## Register a rotated Station camera

Keep the wall print fixed relative to the straight track. Select a recent,
sharp, unobstructed frame with all 48 corners from this installation.
For a small change of view, keep the original calibration image and supply
the new one separately with the original rectified panel edge as the seed.

```bash
python3 -m oasis_perception.nodes.boxcar_video "$base/registered" \
    --reference "$original" --current-board "$current" --seed "$edge" \
    --seconds 30
```

Registration fits both poses using the same SD intrinsics. It maps
original tracking pixels through the visible side at 201 mm into the
new camera, then composes with the distortion map. A warp at the wall
would introduce depth-dependent error at the car. The software rejects
a large shift, a cropped tracking window or a bad fit. Check the new
rectified view and stable edge over a dwell before admitting a campaign.
Acquire a fresh reference if the camera moves again. With the print
obscured, a previously fitted transform assumes the mount has stayed put.

The right-handed wall frame has its origin at the print center, X right,
Y up and Z toward the track. In registration.json, camera_from_board
maps homogeneous wall millimeters to rectified optical coordinates
(right, down, forward). Its inverse gives the camera pose on the layout.
For a valid edge, motion.jsonl stores the wall point in mm, wall_y_mm
and assumed_face_z_mm respectively, plus camera_x_mm, camera_y_mm and
camera_z_mm. Missing observations have null coordinates. The existing
x field remains a reference-view pixel. The measured 185 mm centerline
and half body width of 16 mm constrain the surface depth. Only X is
used for travel. Y follows the scan line and does not track a fixed
feature vertically. These observations cannot establish the car's
centroid, roll, wheel lift, or departure from the assumed plane.

## Measure delivery under lap load

Record the calibrated Station view with `--lap --jpeg --retain-all` for
timing studies. Omit `--retain-all` for the usual bounded prehistory.
The video client saves the received JPEG bytes and distributed detections.
The tracker rectifies once per exposure and publishes before storage.
A bounded writer drains at shutdown. Queue overflow or an I/O error
ends the observer, so missing evidence eventually stops an active lease.
Keep rendering and final bag analysis off the control host.

`delivery.csv` has one row per received image or detector result. Join on
`exposure_ns`, never row number. Station runs camera_ros. Its header uses
the sensor timestamp when available, with a node-time fallback. The
MegaPegasus downscaler consumes H.264 and publishes the local SD JPEG.
The image source timestamp therefore includes exposure, camera processing,
encoding, transmission, H.264 decoding, resizing and local publication.
Without a matching upstream packet trace these costs cannot be separated.
DDS to callback measures the wait in the reader. Decode, tracking, motion
publication and archive completion use separate timestamps. The board
row measures the distributed detector's publication on that exposure.
The independent Boolean board topic has no exposure stamp.

Give each of `train test lap` and `train supervise lap` its own
`--timing PATH` pointing to a new file. The participant buffers up to
200,000 rows in memory, counts overflow and writes only after stopping.
A receive row compares the incoming exposure and previously accepted
exposure with callback entry. Subtract the prior exposure from the
incoming DDS receipt to test continuous delivery. A decision row has
the ages of the latest and penultimate views. The latter can be two frame
periods behind, so it is diagnostic. The latest view must remain fresh
at every renewal. An unchanged view gives no extension. A zero previous
age denotes missing history. Exclude rows after the first rejection when
assessing the lifetime of the original locked view.

One clock comparison crosses hosts. Allow up to 1 ms of inversion between
a metadata publication on MegaPegasus and DDS arrival on Station only.
The publication must still precede callback dispatch. The exposure must
precede local receipt, advance strictly and remain under 250 ms old.
Neither the previous-exposure deadline at receipt nor the live lease
deadline changes. Test rest, timing and ownership anew after any stop.
Never merge observations across a terminated trial to credit a lap.

With `train test lap --defer-analysis`, a closed SQLite spool with a
verified count is marked `captured`. Copy the entire session after the
writer exits. Run `train derive SESSION` on a ROS workstation to create
a new native bag and derived files under reports, retaining the raw
spool. Conversion uses no command publisher. Verify the exported count.
An interrupted session requires investigation. The ordinary recorder
continues to materialize its bag locally by default.

### Station under changing LED light

The Station launch enables `correct_shading` for the large wall print.
Other cameras retain the original default. The sector-based detector
searches a denoised half-size image divided by a smooth estimate of
illumination. This assumes squares around 32 pixels wide in the SD view.
It returns corners in original pixel coordinates and checks the interior
of every square against that exposure at full resolution, with the same
illumination correction. The outer ring and the minimum relative contrast
test still apply. No prior frame is reused, including on an invalid image.
The first new occlusion still commands a stop.

For lighting regressions match raw SD frames and distributed detector
results by original image stamp. A JPEG of the same exposure may produce
different corners. Test an empty board through a lighting cycle and
replay covered and transition frames in both directions before treating
new arrival measurements as validated. Exclude hand placement from lap
counts. Keep camera-only recovery separate from the traction service.
