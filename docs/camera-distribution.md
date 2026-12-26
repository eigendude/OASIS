# Camera distribution

Names are relative to `/oasis/`. Use the original integer exposure stamp for
every join. The same exposure can appear on several topics. Each publication
has its own DDS sequence and publication time.

| Camera | Original encoded packets | Matching calibration | Normal delivery |
|---|---|---|---|
| Station | station/image_raw/h264 | station/image_raw/h264/camera_info | Wired to MegaPegasus, one VAAPI decode |
| Desk | desk/image_raw/h265 | desk/camera_info | Wi-Fi to Precision, NVDEC, unchanged packets on desk/hd/image_raw/h265 |
| Falcon | falcon/image_raw/h264 | falcon/image_raw/h264/camera_info | Wi-Fi to Precision, NVDEC, unchanged packets on falcon/hd/image_raw/h264 |
| Hallway | hallway/hd/image_color/h265 | hallway/hd/camera_info | Kinect on Cinder, VAAPI to MegaPegasus |
| Hallway registered depth | hallway/qhd/image_depth_rect/compressedDepth | hallway/qhd/depth_camera_info | Lossless PNG, 16UC1 millimeters, zero invalid |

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
