# MacBook camera and IMU replay

The Mac14,9 comparison is offline and experimental. [Acquisition and
calibration](mac-sensors.md) describe the physical recordings. No topic,
launch default, device property or camera authority changes here.

## Why the original stationary update never fired

The original angular test bounds relative rotation by adding the full
spreads of both absolute poses. The opening term alone contributes
0.02 rad per pose. Even coincident rotations need 0.04 rad of allowance.
At 0.04 rad/s the longest eligible pair (0.2 s) permits 0.008 rad.
Even the longest history (0.5 s) permits only 0.02 rad. Either test
therefore rejects every applicable pair. The camera and survey terms
increase both spreads. Separately the visual witness expires at 135 ms
from exposure. Restarting a detector each time visual support expires
can prevent completing its 350 ms dwell.

The replay records each applicable veto independently. It includes the
counterfactual age even if no visual witness could have passed. The
force and gyro entry checks guard bias learning. Missing pose support
is counted separately. See the exact intersections in the study's
`gates.csv`. Overlapping counts cannot be added.

## Estimator

A bounded fixed-lag fit suits a short, delayed visual horizon with shared
map uncertainty and a missing external velocity reference. A conventional
error-state filter would need calibrated inertial process noise and the
cross-covariance of temporally filtered camera fits. Treating those fits
as independent leads to unwarranted confidence. The window solves a small
local trajectory problem conditional on the measured inertial increments.
It keeps each exposure once. It makes no optimality or absolute probability
claim.

* Group by host, sensor identities, calibration, map, shared factor order
  and clock epoch. Restart on a new epoch or discontinuous IMU. Source and
  availability are separate integer Unix nanoseconds. Restrict comparisons
  to a single local clock mapping. Motor Study's ExposureSequence supplies
  the pre-mask time axis. The recorded corner reconstruction uses the
  existing CameraMount, registration checks, reference map, walls and
  correlated survey factors. A prior-only confirmation cannot renew the
  visual lease. The original Tracker supplies validation, actual LAS
  brackets and hinge geometry. Its predicted pose and velocity never
  become new observations.
* Apply the sensor mounting rotation. Integrate trapezoidal gyro increments
  on SO(3). Propagate a provisional gravity direction with a two-second
  low-pass correction near standard gravity. Reduce measured force to the
  hinge by subtracting tangential and centripetal lever acceleration. The
  retained one-second ring holds at most 1,024 time, rotation, velocity,
  displacement and angle records. No IMU increment is learned twice when
  another visual correction arrives.
* At visual exposure recover panel attitude from optical attitude and the
  fixed optical transform. Subtract the rotated 210.4 mm nominal lens arm
  to recover the hinge. Undo the measured opening to recover base attitude.
  Reject discontinuities larger than 25 mm plus 0.30 m/s of elapsed travel
  or 0.25 rad plus 3 rad/s of elapsed turn. These are local model limits.
  Reacquire only on supported geometry. Do not persist a rejected velocity.
* In a 300 ms local window, take the newest exposure as time zero. Remove
  the IMU displacement relative to the tangent there from each observed
  hinge position. Fit the intercept and slope to the residuals. Four
  observations spanning at least 120 ms are required. One initial fit and
  three Huber passes use 3 mm and 10 mrad residual transitions. The small
  orientation correction averages local rotation vectors transported to
  the newest exposure. Suppress averaging above 10 mrad or during encoder
  travel above 0.04 rad/s. A slope above 0.25 m/s or shift above 15 mm
  discards the fit. With insufficient support use the single anchor and
  an unobserved initial velocity allowance of 0.30 m/s.
* For inertial primitives P, V and elapsed time t from anchor a, the
  nonlinear term is P(a+t) − P(a) − t V(a), rotated into T0. This works
  on either side of the delayed exposure. Add the fitted displacement
  and replay the remaining gyro increments. Recompose the panel about
  the moving hinge and return the lens pose. A stationary update sets
  the anchor velocity to zero and preserves impulses since that anchor.
* Expire visual, LAS and IMU support after 200, 100 and 40 ms, respectively.
  Check delivery as well as source time. Continue to consume inertial
  increments during camera loss without emitting a pose. Require fresh
  observations to return. The optional immediate path re-evaluates on
  visual arrival at the last real IMU timestamp. No future sample,
  extrapolation to callback time or second bias update is allowed.

## Stationary evidence

The existing ZuptDetector processes the timestamped gravity-compensated
stream even when the camera is unavailable. Its hysteretic quiet state is
only one input. A constant-speed lift can look quiet to an accelerometer.
The old 40 mm/s test would admit both measured lift speeds if relative
motion were known exactly.

The shadow gate additionally requires at least eight fixes spanning
500–650 ms. A slower ascent at 32.7 mm/s travels 16.35 mm over 500 ms.
The screen allows at most 6 mm in that time, including a 2 mm relative
floor and shared survey differences. The angular check similarly uses
12 mrad/s with a 2 mrad relative floor. These are conditional engineering
screens for this printed scene. They do not certify absolute stillness.

For each knot compare each common survey column to the matching first
column after both have been transported to the hinge. A common encoder
zero rotates about the instantaneous hinge axis. Its difference vanishes
for equal axes. Use the largest excursion across the window, including
out-and-back travel. The maximum median displacement of at least twelve
matched reference corners must also remain below 2 pixels/s over the
span. This veto shares the camera with the metric fit and adds no second
likelihood. Missing corner identities or a missing common basis prevent
confirmation. The quiet static control and observed desk motion informed
the screen, so its performance is conditional on this scene.

A changing lid, rotation, translation, inconsistent fit or insufficient
dwell vetoes learning. Retain separate evidence bits for those cases,
inertial quiet, optical quiet, confirmed rest, constant-speed translation,
ambiguity and loss. The constant-speed label requires over 9 mm endpoint
travel, resolved image motion, over 12 mm/s fitted speed and agreement
with the endpoint slope within 12 mm/s. Whole-laptop translation alone
cannot identify whether a hand or the desk caused it.

Learn residual gyro bias and only the gravity-parallel component of
accelerometer bias over ten stationary dwell periods. The update uses
actual elapsed IMU time on accepted samples. A fresh shock blocks the
correction immediately, even inside detector exit hysteresis. The
unobservable transverse bias, heading reference, dynamic lever and
shutter offset remain calibration questions. Motion slower than these
tests or inside the unobserved latency interval can evade detection.

## Uncertainty and timing

All world vectors use T0, with metres, seconds and radians. The
six-dimensional marginals use fixed-axis translation followed by
rotation. Propagate each visual marginal through its hinge lever.
Use the final robust linearization weights to propagate joint position,
slope and orientation influence at prediction time. For knot Jacobian
Jᵢ and positive weight wᵢ equal to its largest absolute diagonal
coefficient, the bound is

    (Σ wᵢ) Σ Jᵢ Cᵢ Jᵢᵀ / wᵢ

Omit zero influences. This is weighted Cauchy for arbitrary cross-frame
correlation. Do not add the shared columns again as independent data.
Relative survey differences enter the slope allowance. Retain the largest
component residual plus a coherent 1 mm fit floor divided by the fit span.
Keep the initial velocity allowance when a slope is unobservable.
Add timing, angular drift, gravity projection and force allowances over
the prediction age. Transport to the lens with hinge rate and sample age.
The reported spreads are square roots of translation and rotation block
traces. They are conditional sensitivity scales. They do not supply
calibrated ±1σ errors, external accuracy guarantees or safety limits.
The conservative envelope deliberately retains overlapping contributions.

Use actual HID source stamps and callback receipts. Each pair is used
once. The camera stamp is AVFoundation PTS mapped into the same host
timebase. The availability estimate is callback plus measured tag
extraction. It excludes subsequent pose solve, transport, scheduling
and rendering. The retained 50 ms relative timing allowance is a
scenario assumption. It does not bound unmeasured shutter or LAS lag.
The lag sensitivity trial re-associates an exposure with a later
encoder angle already in the buffer, capped at the newest available
sample. It never shifts the optical stamp or uses a future delivery.

## Replaying the study

Use a managed, isolated OASIS build of `oasis_drivers_cpp`. The replay
uses files only. Neither ROS discovery nor an enabled SPU experiment is
needed. Run from the extracted study directory with the executable on
PATH, for example

```sh
laptop_replay --window-cov static.cal move.7.events zupt > replay.txt
laptop_replay --window static.cal lid.7.events instant > arrival.txt
```

The input is whitespace delimited. Each event begins with `imu` or
`visual`, delivery ns, source ns and a nonzero epoch ID. The IMU tail
contains encoder ns, nominal opening radians, specific force XYZ in
m/s² and gyro XYZ in rad/s. A visual tail contains camera XYZ, rotation
matrix, 6×6 pose marginal, count of ordered shared columns, the columns
of six scalars each, marker count and groups of marker ID followed by
four ordered pixel pairs. Matrices use row-major order. Shared columns
must preserve mode order, sign, units and identity over the epoch.
CameraMount fitted the original pixel coordinates with native Desk
intrinsics. No frame may appear as both a training and withheld fix.

Use `original` for the instrumented two-fix implementation, `window`
for the robust fit, `zupt` to enable stationary updates or `instant`
to also refresh at camera arrival. All ablations branch from `window`.
`no-force` and `no-gyro` disable the named propagation input.
`no-hinge` freezes the prediction at the opening used for the visual
anchor. It still needs the exposure-time hinge. `no-window` disables
multi-fix regression. `lag140` changes only the angle association.
These are estimator experiments with the same input leases.

The header identifies all columns. Keep the integer stamps and the
validity bit. Missing fields are NaN. A missing common basis can make
a relative bound infinite. Quaternions are xyzw. Flags can overlap.
See MotionFlag and WindowVeto in LaptopWindow.hpp and RestVeto in
Laptop.hpp. The compact form reports marginal spreads. The covariance
form appends the full base and camera envelopes. Keep both the original
visual covariance and its shared factors when relaying the evidence.

## Hallway

The offline `Articulated.WindowReplay` fixture consumes
`OASIS_WINDOW_TAPE` and writes raw 1632×736 BGR frames to
`OASIS_WINDOW_BGR`. It uses the existing Hallway GLB renderer and
validates both base and lens against the kit. Each view has its own
clock checks. The gold pose is the last unpredicted camera measurement.
Drawing its base requires the measured opening at that exposure. The
other panels use original fusion and the immediate window with stationary
updates. Read rotation vectors in degrees and base Z relative to the
first supported hinge. The steady label describes the delayed visual fit.
The bar shows elapsed visual support out of
200 ms. The plot and movie are all-frame diagnostics. Only the separate
masked results score predictions.

## Integration decision

Keep this path opt-in and in shadow. Reuse the existing sensor owner
and camera history. Consume the joint identity, exposure, availability,
visual marginal and common factors once. Propagate withdrawal immediately
and never transfer calibration between MacBook, Satellite and Studio.
Do not publish a second camera, feed a prediction back as a reference,
or train a stationary bias from an unsupported or predicted pose.

### Physical result on the Mac14,9

See `~/Datasets/Train/Vision/20270101T072010Z-Mac-fusion/index.html`,
`REPORT.md`, `tables.md` and `gates.csv`. The local study preserves
the recording checksums, masks, per-exposure results and replay code.

| Desk recording | Original | Window + ZUPT |
| --- | --- | --- |
| 7th-frame p50 / p95 camera displacement, 154 common checks | 2.59 / 15.74 mm | 2.67 / 14.17 mm |
| 11th-frame p50 / p95, 99 common checks | 2.89 / 14.48 mm | 2.59 / 12.70 mm |
| 5th-frame checks | 0 of 431 | 0 of 431 |
| Quiet 5–28 s p95 speed | 4.45 mm/s | 1.32 mm/s |
| Full visual support time | 85.56% | 85.56% at IMU delivery, 92.07% with arrival refresh |

At the slower steady ascent all 548 supported IMU updates were inertially
quiet. No stationary update was applied there or on the descent. There
are only two recorded traversals. The primary masks yielded no common
held ascent checks. With the lid moving, seventh-mask p95 angular error
worsened from 0.715° to 1.044°. The lid 11th-frame median displacement
rose from 15.19 to 17.86 mm. Neither shutter latency nor fixed hinge
delay was identified, and no internal Apple fused payload was received.
These are residuals against other exposures of the same camera and map.
They do not demonstrate general superiority to the existing camera path.
