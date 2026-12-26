# Miniature traffic cones in T0

The [camera HUDs](camera-localization.md) share a map of upright 35 mm
orange cones with two white bands. The search covers the three Fredrik
tabletops in their surveyed positions. It assumes a cone stays still
between observations. It has no input to train motion or protection.

| Host | Source within /oasis | Registration at the same exposure |
| --- | --- | --- |
| Cinder | hallway/hd/image_color_rect | hallway/optical_pose |
| Precision | desk/hd/image_raw | desk/pose and desk/hd/camera_info |
| Precision | falcon/hd/image_rect_full | falcon/pose |

The existing HD grids on Hallway and Falcon use the same pinhole
intrinsics as the tag solve. Desk rectifies with its own lens when needed.
The Kinect supplies 512 × 424 native infrared. HD registered depth
resamples the depth grid. Neither supplies an independent HD view of
the stripes. A cone which spans 11–19 pixels in Hallway color spans
only about 4–7 native IR pixels. Station sees the close-up at J1.

## Reading the map

Use sensor-data QoS on `/oasis/world/traffic_cones` and
`/oasis/<camera>/traffic_cones`. Both use
[TrafficConeArray](../oasis_msgs/msg/TrafficConeArray.msg). Keep the full
messages with the source images, camera info, world map and survey for
replay. Join by ROS exposure stamps, including each nested observation.
Use the world header for map publication time. Durations use a monotonic
clock. Do not subtract an unsynchronized host clock to infer latency.

Precision's Desk component assembles the map even while Desk is hidden.
The source workers run independently of HUD demand. They select at most
one exposure every 160 ms, about 5 Hz on the 15 Hz streams. An exact
join is required. One waiting job can be replaced by a fresher one.
No new video crosses machines. The world map runs at 10 Hz.

The detector projects the support and nominal height through each lens.
It checks both flanks, the tip, the two white bands, the darker stripe
between them and the change in color toward the foot. Per-channel
highlight statistics adjust for the illuminant. For resolved stripes,
compare the green to red ratio against the bands on the same cone.
A saturated reflection can be red even on metal. A row of neighboring
silhouettes can support a weak match at small scale. Yellow guards,
reflections, occlusion, clipped channels and too few illuminated pixels
remain sources of errors. Scores rank candidates within a frame.
They are not calibrated probabilities.

Three direct matches seed a small grayscale template. Reproject its
anchor and search within two to four pixels for the same pattern under
changed lighting. This needs fresh band contrast and a normalized
correlation score of at least 0.63. At heights of 22 px and above the
threshold rises to 0.90. Initial detection at that scale requires orange
pigment in the separator and a continuous print across each band. This
helps reject the illuminated studs on curved track. A direct match scores above 3. Only a
direct match can extend the 45 s template lifetime. A cold start under
a saturated color may wait for a different phase of the lighting cycle.

Three distinct hits confirm a source track. Four consecutive misses or
1.2 seconds without a supporting exposure remove it. Association considers
one observation per camera within that 1.2 s window. The matcher
reuses pair costs until a group changes. It minimizes distance to the
rays and checks parallax, the reprojection in each image and distance to
the tabletop. No target count is assumed. IDs may change after a split,
loss of a contributing view or restart. A missing source or an empty map
cannot establish that the track is clear.

Each HUD selects the latest map at or before the displayed exposure.
Maps expire after 500 ms and source evidence retains its own deadline.
The orange outline and two bands mark the projected 35 mm vertical axis.
A solid fill indicates triangulation. An open icon indicates the
single-view tabletop assumption. Hallway projects into the final orbit
eye. Station includes a plan of all mapped cones along the track with a
count, white points for triangulated cones and orange rings for single
views. These are annotations through occlusion.

The optional Falcon SLAM view has a separate metric plan. X increases
to the right and Y increases toward the top. Its white points and orange
rings have the same meaning as on Station. The monocular reconstruction
has no surveyed scale or origin in T0. The plan appears on fresh SLAM
frames only. It does not wake the SLAM worker.

## Position uncertainty

The base centre is in metres in [T0](coordinates.md). With one view the
ray intersects Z = 0. Zero conditional variance in Z does not mean a
surveyed height. Multiply the support Jacobian by a proposed change in
tabletop elevation to see the first-order displacement. With sufficient
parallax, all three coordinates come from the rays. The 18 mm elevation
gate is a matching rule, not a measurement of table tolerance.

Each observation retains the optical frame, exposure, pinhole matrix,
camera pose and full covariance, pixel coordinates, expected height,
contrast score and local pixel model. The 1 px lateral and 2 px vertical
scales allow for image quantization, blur and partial coverage at the
base. Template matches use 1.5 px and 2.5 px respectively. These
are engineering assumptions, expressed as conditional standard deviations. The program differentiates the
actual intersection in fixed T0 axes with respect to six camera
coordinates and both pixel coordinates for each support.

The 3 × 3 pixel contribution in square metres assumes independent
conditional pixel errors across cameras. The remaining contribution is
a conservative covariance envelope. For N views the bound uses N times
the sum of the propagated camera marginals by Cauchy–Schwarz. It allows
unknown cross-camera correlations. Repeated hits have no statistical
weight. For two cones sharing a pose, retain the shared term
`J_a P_pose J_b^T` when forming a joint estimate. The topics do not
supply a calibrated joint posterior across distinct poses or times.

Calibration bias, clock offsets, ambiguous matches, footprint placement,
height tolerance and unknown support elevation remain unresolved. Do
not interpret the envelope as a calibrated confidence level or a hard
position bound. Validate physical accuracy against independent surveyed
cone positions before using this display for metrology.

## Persistent T0 cone map

The camera workers in the depth pose visualizers share each sampled
native HD exposure and rectification between the original and neural
detectors. Precision handles Desk and Falcon and owns the single 10 Hz
fusion timer. Cinder handles Hallway. The Station plan subscribes on
the rendering host. No new camera stream or control input is needed.
The standalone `neural_cones` program is for isolated replay with the
same code. Do not run a second world owner on the production domain.

### Evidence

* `/oasis/<camera>/cone_frame_v2` carries one exposure, including an
  empty scan, model, pinhole K, optical frame, T0 transform, marginal
  covariance, estimator epoch, survey revision and sampled BGR. The
  only remote input to neural fusion is compact Hallway evidence.
* `/oasis/world/cones_v2` contains measured bases, location IDs,
  evidence, per-camera exposure stamps, conditional uncertainty, search
  statistics and lifecycle. The header dates the publication. Inspect
  each landmark's `last_ns` for age, and the estimate's observations for
  which actual measurements produced the selected medoid. Neither a
  repeated publication nor the arrival time is an independent hit.
* `/oasis/world/traffic_cones` remains available and warm for automatic
  fallback. The legacy neural topics remain available on demand. The
  two maps have separate ID spaces. Keep neural evidence outside the
  train estimator and protective limits.

Only native, exactly joined image and pose pairs enter the pipeline.
Desk also needs exact camera info. Hallway keeps its measured optical
solver for the conventional detector. A versioned registration trace
joins on the same exposure and supplies the neural estimate. Conditional
support and predictions cannot renew a landmark. Motion and estimator
resets inhibit negative evidence. The older exact pose works without a
trace. The shared alignment contribution is already included in the new
marginal. W0, W1 and the surveyed optical residuals stay fixed.

### Selection and persistence

Thresholding a set after greedy assignment can discard both a bad
match and a competing good match. Instead the source tracker offers
confirmed rays. Candidate construction considers singletons, cross-eye
pairs and connected triples. Reprojection costs include pose Jacobians,
pixel noise, support height, projected 35 mm scale and parallax checks.
The encoder sees appearance. The symmetric match head sees geometric
summaries and absolute latent differences. No camera ID, timestamp or
T0 position enters its input. Its output is a logit. The existence
rank, utility margin and conditional measurement covariance answer
different questions. None is a calibrated probability of identity.

The generic packer decomposes the observation conflict graph, seeds a
feasible solution and branches within each ambiguity component. A
counterfactual solve forbids a chosen offer to expose alternatives and
bound its utility loss. One observation cannot be spent twice. The
search gap pertains to the generated offers. Generation truncation has
no such guarantee. The tracker then solves a second exclusive assignment
between accepted groups and remembered locations. The two stages do
not certify a joint optimum across time.

A recent measured medoid retains its covariance and source Jacobians.
No inverse square root discount applies to common camera or calibration
errors across frames or objects. The world checks for coherent projected
jumps with stationary pixels, correlated loss of support, duplicate
observations, uncertain visibility and blocked sight lines. A missing
camera casts no removal vote. Loss of all support eventually forgets a
location without certifying physical removal. A relocation requires an
isolated loss and gain, new image support in two views and previously
clear destination pixels. Reappearing or interchangeable cones can have
unknown physical identity. A location ID does not identify a particular
piece of plastic.

Only confirmed or recently relocated measurements enter the atomic
checkpoint at `~/.local/state/oasis/cone-world/landmarks.cdr` on
Precision. A matching survey, calibration, desk transforms and model
permit a tentative restore. New hits must revalidate it. A different
pixel grid drops old pixel associations, including on first contact
after a restart. Until revalidated, prior locations carry zero support
and stay off the HUD. The plan count excludes occlusion diamonds and
removal crosses. The cache is disposable.
Set `OASIS_CONE_WORLD=0` on producers to fall back to the conventional
map. A component overlay rollback must preserve successor deployments.

The native-room replay and training record is in
`~/Datasets/Train/World/20261226T152007Z/`. The private recordings remain
separate from this repository. See its report for weak labels,
comparisons, model selection and limits under changing illumination.


## Standalone neural replay

Run only on an isolated ROS domain containing the recorded sources.
Use one process per camera host. Only Desk publishes the world map.

On Precision run

```sh
ros2 run oasis_visualization neural_cones --ros-args \
  -r __node:=neural_cones_precision -p 'cameras:=[desk, falcon]'
```

On Cinder run

```sh
ros2 run oasis_visualization neural_cones --ros-args \
  -r __node:=neural_cones_cinder -p 'cameras:=[hallway]'
```

Use the installed survey or pass the same `survey` path used for the
camera calibration. The `model` parameter defaults to the installed
`models/cones/cones.txt`. Stop the two processes to end the trial. Keep
the model file and its digest with the observations. The header ID is
a producer label, so verify the file on each host before comparison.

Read `/oasis/<camera>/neural_cones` and `/oasis/world/neural_cones`
with sensor-data QoS using
[NeuralConeArray](../oasis_msgs/msg/NeuralConeArray.msg). Camera messages
are proposals with zero track ID. World messages contain accepted
footprints in T0. Join camera evidence by exact source and stamp.
Independent samplers may select different exposures. Processing time
measures work on that host. It excludes camera acquisition, transport,
queueing and the wait for track confirmation.

### What the model learns

This is a cone-only model of stationary upright objects. It uses a
shared neural image encoder and a permutation-invariant classifier over
the observations of each world hypothesis. Camera calibration, geometry,
temporal association and covariance propagation are explicit. The model
cannot predict movement or infer a clear track from missing detections.

1. Project the 35 mm upright axis and sample the native BGR grid along
   it. Use the two bands as cheap contrast gates. Retain a 7 × 11 patch
   in projected height units. Remove each channel mean and divide by RMS
   with an eight-count noise floor. This adapts the scale matching used
   by [MIT Driverless](https://github.com/cv-core/MIT-Driverless-CV-TrainingInfra)
   to the calibration of each exposure.
2. Encode the 231 samples through 24 and eight ReLU units. Keep up to 48
   isolated peaks with nonnegative singleton logit per eye. The learned
   weights contain no camera names, cone coordinates or target count.
3. Track the proposals using the same time and parallax gates as the
   HUD. For each T0 group, pool the mean and maximum of eight features
   across its distinct eyes. An eight-unit ReLU layer and a scalar
   linear output score the group. This follows the set formulation of
   [Deep Sets](https://arxiv.org/abs/1703.06114). Require a logit of
   at least four for the v1 map. Neither the logit nor its sigmoid
   supplies a calibrated probability of existence.
4. Archive per-eye features in observation order with the model ID,
   source measurements and covariance. The neural footprint noise uses
   the assumed 1.5 px and 2.5 px scales. Global assignment reports a
   utility interval for close competitors. Conditional covariance
   excludes competing assignments.

The shipped v1 weights were fit locally to weak labels on a single
parked layout in white, low light and cycling RGB. A public detector
was evaluated separately. Those weights are not part of this model.
The training set uses a wider one-band proposal gate for hard-negative
mining. The two-band inference gate trades some dim-scene recall for CPU
time. A different print, a moved camera, occlusion or glare can cause
misses and extra detections. The persistent HUD is descriptive only.
Keep the map separate from motion control and safety decisions.
