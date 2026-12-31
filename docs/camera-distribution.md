# Camera distribution

Names are relative to `/oasis/`. Use the original integer exposure stamp for
every join. The same exposure can appear on several topics. Each publication
has its own DDS sequence and publication time.

| Camera | Original encoded packets | Matching calibration | Normal delivery |
|---|---|---|---|
| Station | station/image_raw/h264 | station/image_raw/h264/camera_info | Wired to MegaPegasus, one VAAPI decode |
| Desk | desk/image_raw/h265 | desk/camera_info | Wi-Fi to Precision, NVDEC, unchanged packets on desk/hd/image_raw/h265 |
| Satellite | satellite/image_raw/h265 | satellite/camera_info | Wi-Fi to Precision, NVDEC on the HD relay, visual measurements to MegaPegasus |
| Falcon | falcon/image_raw/h264 | falcon/image_raw/h264/camera_info | Wi-Fi to Precision, CPU H.264 decode, unchanged packets on falcon/hd/image_raw/h264 |
| Hallway | hallway/hd/image_color/h265 | hallway/hd/camera_info | Kinect on Cinder, VAAPI to MegaPegasus |
| Hallway registered depth | hallway/qhd/image_depth_rect/metric_qhd_v1 | hallway/qhd/depth_camera_info | Independent 16UC1 millimeters, zero invalid |
| Hallway depth recorder | hallway/qhd/image_depth_rect/compressedDepth | hallway/qhd/depth_camera_info | Lossless PNG, 16UC1 millimeters, zero invalid |

The source definitions live in `oasis_perception.train.video`. New wired
readers use the original topic. Use the host's existing Fast DDS LAN
profile and the camera's discovery peers. For a limited Falcon reader,
resolve the current Falcon LAN address and use a process-local static
peer. Leave VPN exclusions, netmask checks and shared memory in place.
Discovery multicast does not determine media routing.

Subscribe with the matching transport suffix and reliable volatile QoS.
Use a bounded history. Compose compatible consumers around one decoded
image and its CameraInfo. Keep Station's mixed readers on the shared
memory path. Validate unique exposure counts for both the checkerboard
and the rendered image after changing local delivery. Duplicate
publications can leave the pose count unchanged.

Keep local images, rectifications, renderings,
inference and submission times separate from the source. Preserve the
native fisheye model on Falcon. Its rectified grid has a different
projection. Never use a colorized depth preview as a measurement.

## Precision and MegaPegasus

Precision forwards Desk, Falcon and Satellite packets before local decoding.
On the Dell Precision 5820, the Quadro RTX 6000 decodes Desk and Satellite
HEVC with NVDEC. The Xeon W-2295 decodes Falcon H.264 on one CPU thread.
Separate CPU workers detect AprilTags on both laptop grids and Falcon's
Full rectification. Precision solves all three camera poses against the
landmark map from MegaPegasus. The Quadro encodes their overlays and
previews with NVENC. MegaPegasus uses VAAPI for the forwarded Desk and
Falcon images. It receives only Satellite measurements for tracking.

Check the running HD scaler parameters and the decoder startup logs for
each codec. GPU utilization alone cannot identify which camera uses
NVDEC. When evaluating a decoder change, check the negotiated PCIe width
at both ends and time the full path to host BGR pixels. On Precision's
Gen3 ×1 link the transfer cost outweighed the faster H.264 decode on
the GPU. Recheck both codecs after changing the link or pixel format.

## Independent boxcar optical flow

In the revised launch, MacBook, Satellite and Falcon provide capture,
exposure stamps, camera metadata and encoded video. Keep their perception
launches empty. Leave the Desk survey parameter unset even when the model
is installed. Verify the actual encoder on each camera. The Falcon Pi 5
installation uses software libx264. Hardware compression remains open.

With `OASIS_BOXCAR_OPTICAL=1`, the independent workers measure the rear
axle and follow the car texture between registered images. They have no
input from a fused track, scene query, overlay or another camera. The
motion controller and main estimator have no subscription to these
outputs. Satellite's bounded scene contribution uses its original stripe.

| Camera | Owner | Pixel source | Pose support |
|---|---|---|---|
| Desk | Precision | Shared local 1080p decode | Exact registration |
| Falcon | Precision | Shared distorted 1080p decode | Exact registration |
| Satellite | Precision | Shared 720p decode, one stripe search | Exact registration |
| Hallway | Cinder | Kinect native HD BGR8, independent registered depth | Exact optical pose |
| Station | Station Pi | Pre-encode full-range Y and native panel result | Current lock required for travel |

The production remote scalers deliver BGR8 for color consumers. Flow
derives gray once in this case. When a decoder supplies limited-range NV12,
flow borrows Y with the original stride and holds its owner for the pair.
The chroma remains available for color-sensitive searches. A new encoding,
registration revision or lens breaks continuity. Never introduce a second
decoder or send raw luma across Wi-Fi to satisfy a flow subscription.

Kinect color and depth are separate native exposures. Compute Hallway
flow on local color without an HEVC round trip. Preserve the separate
metric observation. The old optional Desk analyzer locks CoreVideo Y and
UV. Only the Station Pi uses the synchronized DMA-BUF tap. Both laptops
encode via VideoToolbox.

Station travel is a [standalone offline candidate](../oasis_tooling/scripts/station/native/travel/README.md).
MegaPegasus launches no independent Station flow worker. Its checkerboard,
mount, display and legacy commissioning consumers remain. Preserve local
control and optical protection. Retiring legacy pixel consumers requires
a coordinated, exposure-matched measurement handoff with 2L.16.

Each of the four non-Station workers publishes best-effort String JSON on
`/oasis/boxcar/flow/<camera>` using lowercase camera names. The schema
is `oasis.boxcar.flow/1`. All stamps use ROS nanoseconds. Exposures
with no usable camera geometry are skipped. Check exposure coverage
against the video before interpreting the row counts.

* `current` records exposure, pose support, registration generation and
  revision (zero when unavailable), native lens, optical from T0 and
  camera pose covariance in T0 metres and radians. `geometry` identifies
  the compressed survey. `luminance` identifies borrowed Y or derived gray.
* The positions in `peaks` are rear chainage, local search scale, score,
  shared allowance and resolved fraction, in that order. Lengths are
  metres. `located` requires eight of twelve columns and rejects a rival
  scoring at least 90% of the winner. `position_m` is the current fix
  wrapped to the survey. Misses and ambiguous images break the pair.
* Only `tracked` includes signed `velocity_mps`, `displacement_m` and
  the prior calibration and support. `from_ns` identifies the first
  exposure. The Lucas–Kanade pass keeps native x,y pairs, patch error
  and round-trip distance in `matches`. Subtract the projected camera
  displacement from the median pixel shift and resolve along the rail
  tangent. Reject transverse motion and disagreement with the absolute
  position. Flow never acquires a car or advances a lost track.
* `scatter_px` is median residual magnitude. `sensitivity_mps` converts
  that scatter with half-pixel and 25 mm/s floors. Neither quantity is a
  calibrated standard deviation. Shared pose, shutter, codec, survey
  and timing effects remain unresolved. Frame pairs reuse pixels.
* `flow_position_m` blends the current absolute fix with the preceding
  raw fix moved by the measured displacement, using `flow_weight` at
  most 0.2. Never feed a blended fix back as the next anchor. Satellite
  displacement influence is capped at 1 mm and 2% of its absolute scale.
  `position_displacement_speed_scale_matrix` is row-major for chainage,
  displacement and velocity (m, m, m/s). For three conditional input
  scales, the correlation matrix is bounded by 3I. The envelope 3JJᵀ
  retains the shared motion column and the displacement-speed cross term.
  It represents sensitivity to those scales. Absolute covariance remains
  unknown. Never count either endpoint or speed as an independent fix.

## Satellite visual input

On Precision, `satellite_optical` reuses the unannotated 1280 × 720 BGR8
pixels on `satellite/hd/image_raw`. It joins the native HD CameraInfo and
`satellite/registration` by integer exposure. Require a stationary exact
T0 registration with at least two landmarks. A held or predicted pose,
reset or moving registration supplies no support. Search the full surveyed
loop with the panel detector before consulting the primary track.

The absolute topic `/vision/optical/satellite` carries best-effort
`std_msgs/String` JSON. Schema `oasis.satellite/1` includes the survey file
digest, native intrinsics and distortion, original registration with its
pose covariance, image receipt, join and completion clocks in ROS ns.
Each peak contains rear axle chainage in m, conditional search scale in m,
appearance score, shared allowance in m and resolved fraction. Zero peaks
records a miss. The compression bias, shutter timing and seeded lens error
remain unresolved. The search scale is not an accuracy estimate.

MegaPegasus keeps this delayed evidence outside the Station control filter.
The ordinary `scene_at` response may use bit 32 in its visual track. No new
bit reaches control, exact observations, the lagged product or the motion
model. The tracker checks two successive registrations within 100 ms,
with unchanged epoch, calibration and map revision. The current exposure
needs one unambiguous stripe with at least eight of twelve columns, score
at least 0.64, shared allowance at most 32 mm and agreement within 32 mm
of a primary fix no older than 100 ms at that exposure. A preceding miss
is neutral. A preceding rival or a residual change over 16 mm vetoes it.

A fresh observation can shift a scene copy by at most 1 mm or 2% of
the primary position spread, whichever is smaller. The shift fades over
100 ms and ends on a newer primary fix. Expand the positional envelope
by the absolute shift, retain velocity and the original observation clock,
and refuse an envelope above the existing 360 mm cutoff. Repeated queries
always start from the unmodified history. Satellite cannot start, revive,
relocate or keep alive a track.

To audit, subscribe to `boxcar/optical/satellite`. Fields are exposure ns,
receiver ns, peak count, decision (used, held or no-track), signed offset
in m and the visual state at receipt in trace order. A later scene request
rechecks against the history then available. Receipt does not prove a
renderer requested that exposure.

## Wireless fan-out

Desk and Falcon already need Precision for full-resolution tags and HUD
rendering. A second direct reader adds an entire Wi-Fi upload. Use the
wired HD packets and HD calibration on MegaPegasus. Independent readers
can still use the original publisher and original calibration directly.
The generic `packet_relay` forwards serialized FFMPEGPacket samples.
Remap `input` and `output` to distinct absolute topics. The first matched
reader acquires one upstream subscription. The last departure releases it.
Exclude the forwarded transport from the scaler's enabled publishers.

## Capture and replay

A live Station recorder reads `station/image_raw/h264` from
`camera_ros_station`. Verify exactly one expected publisher. Preserve
frame ID, exposure, flags, PTS, byte offsets, lengths, original data,
calibration and receipt clocks. Additional Station readers cost a full
stream. End the subscription at evidence closure.

Historical indexes can identify exactly the same bitstream with
`station/sd/image_raw/h264` or `vision/station/h264`. Preserve those
indexes and their clocks. For isolated ROS replay, remap the recorded
packet topic to the original topic at playback. Select only one copy
and replay the original calibration. Never bridge playback onto the
live train domain.

Check rendered demand on the selected HUD. A diagnostic subscriber
can activate an encoder. To verify routing, join the writer GUID and
destination at each receiver, and compare matching exposure, length
and payload checksum. Count each multicast datagram once at the source.
Report camera startup, packet delivery, detector decisions and display
submissions separately.

The MegaPegasus tracker shares one UDP receive socket across several
video feeds and registered depth. It requests a 1 MiB receive buffer
in a private copy of the generated LAN profile. Keep explicit operator
profiles intact. Check the actual allocation with `ss -unmpa` and the
socket drop delta during a matched video window. Linux can cap the
request and includes kernel accounting in its reported buffer size.

## Registered depth

On nas, MetricPublisher runs inside the Kinect container. A matched
subscriber enables its local raw subscription at the next 100 ms poll.
The bridge still supplies the original registered PNG on demand. Capture
and replay tools that index compressedDepth keep that topic and format.
Use one transport per tracker. The production launch selects metric_qhd_v1.
Set `OASIS_DEPTH_TRANSPORT=compressedDepth` in the receiver's launch
environment for PNG or load TrainTracker with its standalone default.
The startup-only depth_transport parameter rejects unknown choices.
Upgrade the publisher first and revert the receiver first. Preserve the
image_transport plugin and CameraInfo writer in both directions.

### Wire format

A sensor_msgs/CompressedImage carries the original positive exposure,
kinect2_rgb_optical_frame and exact format `16UC1; oasis metric_qhd_v1`.
Each DDS writer GUID and sequence number identifies a delivery. The
standalone sample has no prior-frame state. Match the depth CameraInfo
on exposure, optical frame and geometry. Retain the original stamp when
replaying. Treat an absent, damaged or unmatched exposure as unavailable.
The worker discards invalid pixels as a whole frame on decode failure.
A later valid exposure can start a new stream immediately.

The payload is little endian. Its ten 32-bit header words are magic
0x01363144, exposure ns (low word then high), compressed mask length
and six symbol counts. A final IEEE CRC-32 covers every preceding byte.
Zero mask length and zero counts select exactly 960 × 540 raw uint16
samples in row-major order. Otherwise a single Zstandard frame expands
to a 64,800-byte validity bitmap, low bit first. A single zlib stream
follows with the six symbol arrays and a shared escape tail. Every set
bit contributes one byte to one group. Byte 255 consumes the next uint16
from the tail. Group and tail lengths must be exhausted exactly.

At each valid pixel, let L, U and D be the left, upper and upper-left
depths. Off-image or invalid neighbours are zero. With three valid
neighbours predict L + U − D and group by the number of thresholds
3, 8, 16, 32 mm strictly exceeded by |L − D| + |U − D|. Otherwise
use group 5 and predict U when present, L otherwise. Subtract modulo
65536 and zigzag the signed 16-bit residue. No depth clipping, filling
or quantisation is permitted. A different grid or representation needs
a distinct version and topic. The CRC detects accidental damage only.
