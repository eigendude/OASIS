# Train kinematics

Use the [measurement handoff](train-measurements.md) and the offline
study in `~/Datasets/Train/studies/train-kinematics/20261219T092331Z/`.
The report opens from the Train catalog. Its README describes acquisition
groups, replay methods and the distinction between repeatability and
external accuracy. Keep the scoring contract intact.

## Clock and image identity

The camera name and integer source ns identify a frame within one original
recording. Preserve the topic, original bytes and their digest. Split at
clock resets. A header does not guarantee a physical exposure midpoint.

* Station and Falcon select camera_ros with 8,000 µs requested exposure
  and 66,667 µs frame limits. At dependency revision 9a48529d the driver
  subtracts elapsed steady time since SensorTimestamp from ROS now, or
  falls back to now. The [libcamera definition](https://github.com/raspberrypi/libcamera/blob/main/src/libcamera/control_ids_core.yaml)
  refers to first-row exposure in boot time. The driver assumes monotonic
  time. A suspend offset, line-readout time, achieved exposure and clock
  residual need separate evidence. Do not add a universal half-exposure
  correction. Image, CameraInfo and per-frame diagnostics copy this header.
* Hallway uses host ROS time immediately after the SDK frame wait
  (oasis_kinect2 f02d746e). RGB and depth have independent acquisition
  calls. The SDK packet timestamp identifies native color internally.
  It is not the published host timestamp. Buffering before that wait
  returns remains unmeasured.
* The observer pairs metadata by exact stamp. Calibration metadata
  identifies the projection, not when the mount was surveyed. Station
  uses a fixed transform. Hallway needs a current world pose, which can
  be confirmation of an older fit. Falcon requires matching full image,
  intrinsics and detections. A timer polls at 10 ms, waiting up to 600 ms
  for HD metadata. Image transport, encoding, best-effort delivery,
  queues and callback work add latency. A separate subscriber cannot
  establish owner receipt.

## Optional evidence

Set the observer's string parameter `evidence_path` to a new JSONL file in
a writable directory for an isolated recording. Empty disables recording.
Record the original images and source diagnostics alongside it. The
sidecar stores references, never image data. A writer thread drains 256
pending metadata rows and stops at 256 MiB. Check the cumulative lost
counter, encoding failures and shutdown warning. An incomplete log
cannot establish complete membership. Match by camera, channel and ns,
not file adjacency. All internal optical distances are mm, velocities
mm/s, timestamps integer ns, offsets pixels. ROS payloads retain SI units.

Schema 3 declares T0. Schema 2 used J1_base and schema 1 used the
original print survey for global poses. The fixed Station lens in those
two historical editions used the level J1 contact grid. Match the
calibration hashes and [convert at ingestion](coordinate-migration.md)
before comparing spatial fields. Retain the raw source beside the replay.

| Observer event | Fields and interpretation |
|---|---|
| calibration | SHA-256 of both configuration archives and fixed Station transform. Unknown mapping error stays null. |
| receipt, settings | Frame ID, channel, header ns, DDS publication and receipt, host dispatch, encoding and size or original metadata. Settings require delivery of matching driver diagnostics. |
| registration, pose | Falcon quads in receipt, tested IDs, accepted mask, initial corner residuals, final optical matrix and published pose covariance. Hallway pose and covariance come through receipt. Rejected Hallway landmarks require an upstream tag recording. |
| detection | Reason, branch, available scores and runner-up, visible fraction or projected width, image offsets, scale, absolute raw result, previous and accepted flow source, displacement and refined result. Negative speed sigma means missing. |
| attempt | Trigger, latest stamps, nearest eligible pairs, rejected subsets, selected pairs, normalized weights, residuals, effective epoch, ROS estimate and emission. Follow the Falcon detection's seed back to its original camera and ns even if absent from the mask. |
| duplicate, eviction, invalid or late input | Match unmatched receipts against cache events and the end of the record. Distinguish missing delivery from a detector miss. |

The 12-sample per-view history clears on a miss. The 333 ms Station and
Hallway check tests stream liveness. A delayed Falcon trigger can use
an older selected exposure if that view is still live. The selected and
trigger ages must each be 0–650 ms. Require at most 100 ms offset per
source and 100 ms span within an accepted combination. Future timestamps
relative to the processing clock are ineligible. The Falcon image deque
holds eight messages. Newer accepted stamps supersede reordered inputs.

## Effective epoch

For inverse-variance fractions w, compute the shortest unwrapped offsets
around one source. Average position and time with the same w. Subtract
the integer trigger before weighting ns. This is exact for constant
signed speed on the accepted arc. For constant acceleration a, the
position discrepancy is a times the weighted temporal variance divided
by two. Consensus uses the 650 mm/s² unknown-drive process scale for
this term, independent of any actual drive. Change this scale for
sensitivity tests. Measured clock jitter can enter separately through
optical speed. Default uncertainties condition on the source clocks.
Neither those weights nor repeated fixes remove common survey bias.

Each camera can trigger on its own latest valid exposure within 333 ms.
Station searches J1 ±256 mm. A single match has unit position weight
and preserves its exposure time. Prefer compatible groups and choose
between groups of the same size by uncertainty. Only new exposures add
precision. An older view can corroborate a new observation with zero
weight. The mask names new contributors. The tracker accepts any one
camera and suppresses reused or nonadvancing fixes.
LK speed refers to the displacement midpoint. Weight
speed separately, accounting for acceleration since that midpoint.
Do not infer rest from zero speed when the variance is negative.

The camera observation and published effective time can differ. Query
the time-indexed scene at the image stamp. For offline tracker analysis,
pass caller-owned `TrackerTrace` storage to `Correct` or `At`. Inspect
step count against capacity, the retained drive steps, measurement,
prior, gate and update innovations, gains, decision and posterior.
An operational forecast must remain labeled as such.

## Retrospective reconstruction

Use `oasis_perception.train.kinematics` with the calibrated `Track`.
The API accepts absolute template observations only. A camera-specific
bias is subtracted. Common registration and survey translations propagate
through the fitted coefficients. The estimate is conditional on relative
timing, geometry, candidate selection and residual independence. Do not
mix flow, HUD positions, controller samples, or alternate copies of the
same image into the input. LK already reintroduces a fifth of the
absolute position residual.

```python
from oasis_perception.train.kinematics import Detection, reconstruct

samples = (Detection(camera, ns, position, sigma)
           for camera, ns, position, sigma in absolute_matches)
for point in reconstruct(track, samples, window_ns=667_000_000,
                         max_gap_ns=200_000_000, max_speed_mm_s=1200):
    save(point)
```

The example uses ten nominal 15 Hz intervals, a three-interval gap and
a conservative ambiguity envelope of 80 mm per nominal frame. These
are analysis parameters. See the study's support sweep. Mark known
registration changes or manual placements with reset. Supply an
independent physical bound if winding matters. No method can distinguish
an unseen integral lap or small hand movement from valid appearance alone.

A centered local fit uses actual source intervals and two Huber
reweightings. At least five distinct times support curvature, three
bracketing times support velocity. Singleton and boundary values report
position only. No interpolation or forecast is emitted. Covariance axes
are position, velocity and acceleration as available. Use actual support
duration for bandwidth comparisons. Report nominal chainage separately
from integrated 3D length. J1-relative axle travel is the signed shortest
difference from 128 mm. The registered panel edge, +40 and +70 planes and
configured parking goal stay in their original local frame.
