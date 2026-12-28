# Camera distribution

Names are relative to `/oasis/`. Use the original integer exposure stamp for
every join. The same exposure can appear on several topics. Each publication
has its own DDS sequence and publication time.

| Camera | Original encoded packets | Matching calibration | Normal delivery |
|---|---|---|---|
| Station | station/image_raw/h264 | station/image_raw/h264/camera_info | Wired to MegaPegasus, one VAAPI decode |
| Desk | desk/image_raw/h265 | desk/camera_info | Wi-Fi to Precision, NVDEC, unchanged packets on desk/hd/image_raw/h265 |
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

Precision forwards both compressed streams before local decoding. On the
Dell Precision 5820, the Quadro RTX 6000 decodes Desk HEVC with NVDEC.
The Xeon W-2295 decodes Falcon H.264 on one CPU thread. Separate CPU
workers detect AprilTags on Desk's native image and Falcon's Full
rectification. Precision solves both camera poses against the landmark
map from MegaPegasus. The Quadro encodes both HD overlays and their
previews with NVENC. MegaPegasus decodes the forwarded images with VAAPI
and matches each image to its camera pose by exposure stamp for tracking.

Check the running HD scaler parameters and the decoder startup logs for
each codec. GPU utilization alone cannot identify which camera uses
NVDEC. When evaluating a decoder change, check the negotiated PCIe width
at both ends and time the full path to host BGR pixels. On Precision's
Gen3 ×1 link the transfer cost outweighed the faster H.264 decode on
the GPU. Recheck both codecs after changing the link or pixel format.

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
