# MacBook camera

See [Mac sensor acquisition and laptop pose](mac-sensors.md) for the optional
Hallway comparison, host calibration and offline capture.

See [native Desk optical measurements](desk-optical.md) for the MacBook
pre-encode producer, registration and fallback contract. The Desk launch
uses the installed train survey. Satellite supplies a delayed [visual boxcar input](camera-distribution.md#satellite-visual-input) on Precision.

On macOS 14 or newer, the MacBook drivers launch starts
`avfoundation_camera --container` as `/oasis/perception_container_macbook`.
The host keeps the capture session and macOS event loop on the main
thread. The webcam publishes 1920×1080 BGR images at 15 fps. The camera
and microphone use the Desk zone. The device retains its calibration name
and host ID `macbook`. Hostname normalization maps `Office-MacBook-Pro.local`
to the MacBook.

Precision relays `/oasis/desk/image_raw/h265` to
`/oasis/desk/hd/image_raw/h265` and decodes the stream once for local
vision. The AprilTag detector and GPU MediaPipe Heavy pipeline share
`/oasis/desk/hd/image_raw`. A separate CPU process detects full-resolution
tags so GPU contention cannot queue tag searches behind other vision work.
The pose pipeline runs on demand. Kodi reads `/oasis/desk/hd/pose_image/h265`.
Precision pairs `hd/apriltags` with matching `hd/camera_info` to solve the
T0 camera pose and estimate [optical motion](camera-localization.md).
MegaPegasus joins `/oasis/desk/pose` to the original HD packets by
exposure stamp for train localization. Check for nonzero focal lengths
if tags arrive without `/oasis/desk/forward_speed`. This topic measures
camera motion along optical Z in m/s. Train velocity is the
`velocity_mps` field of `/oasis/boxcar/track`.

The Train HUD reads `/oasis/desk/hd/train_image/h265`. Precision draws
detected AprilTags and pose landmarks directly on `hd/image_raw`. It
projects rails using the T0 camera pose and CameraInfo for that exact
exposure, then draws the boxcar from `/oasis/scene_at` when available.
A missing pose leaves the live image and detected tags visible.
The original HD packets remain
available to the tracker without any graphics. Compare tag and T0 pose
arrival with the start of the 110 ms render window on Precision. Match by
image stamp. Body landmarks use two detections to appear and expire after
300 ms without another match. Camera registration still requires the
exact exposure, including after desk height changes.

## LEGO Satellite

On Ventura the driver discovers built-in wide-angle cameras and uses
their native orientation. Satellite captures its FaceTime HD camera at
1280×720 and 15 fps under `/oasis/satellite/image_raw`. The camera uses
the calibration name `satellite` and frame `satellite_camera_optical_frame`.
The installer seeds an absent calibration only on the Satellite MacBookPro14,1.
Keep the original orientation and capture mode.

The provisional field fit on 2026-12-28 used 17 exposures of surveyed tags
0, 1, 8 and 9. With square pixels, the principal point fixed at (639.5,
359.5) px and zero distortion assumed, the focal length was 1164.37 px
and the reprojection RMS was 1.49 px. On 182 later frames with pose
refitted per exposure, RMS was 2.08 px and the largest residual was 3.05 px.
These are observed residuals. The tags span a narrow band and repeated
views share survey and lens errors. Pose covariance is conditional on the
lens model. Use this fit for display only, pending independent calibration.

Grant Terminal camera access in the logged-in session. The Satellite
assignment leaves the microphone off. The driver hosts the optional raw
preview in `/oasis/perception_container_satellite`.

Precision's `satellite_packet_relay` forwards `/oasis/satellite/image_raw/h265`
unchanged to `/oasis/satellite/hd/image_raw/h265`. The HD scaler decodes
that stream once with NVDEC. MediaPipe Heavy and the AprilTag detector
share that image on Precision. The annotator draws body landmarks and tag
corners. Satellite's own camera pose registers the surveyed rails and
available train scene to the image. A missing pose must never fall back
to Desk's camera history.

Satellite keeps 16 cone maps at 10 Hz to cover transport and rendering
delay. Each map must still precede or match the exposure by less than
500 ms. For display, confirm a new skeleton on two detections and let the
latest measured pose expire after 400 ms. When the body is detected but
the face crop disappears, a single nearby subject can use the last face
for up to 200 ms, translated by nose displacement. A change of more than
36 px at the nose or either shoulder disables this fallback. The renderer
never publishes a carried pose as a measurement.

On the MacBook Demo HUD, Down selects the original HD packets from the
relay. Right and Satellite's fullscreen Kodi view both select
`/oasis/satellite/hd/annotated/h265`. Up shows the Hallway HUD and Falcon
above Desk and Satellite. Desk and Falcon use their respective
`hd/train_image/h265` streams, including mapped cones on Falcon. Left returns to video. Spaceship
reads `/oasis/preview/satellite/hd/annotated/h265` at 200×128 and 5 fps.

## Desk image quality

Use 1920×1080 for the widest native landscape image and the matching
calibration. The taller 1760×1328 and square 1552×1552 modes change the
framing. The Desk launch keeps 15 fps for sustained full-size delivery.
It requests JPEG quality 100 on demand and uses VideoToolbox HEVC with
one keyframe per frame so each packet decodes independently.

The managed FFmpeg encoder uses a nominal 100 fps clock. The Desk target
of 150,000,000 bit/s on that clock budgets about 1.5 Mbit per picture,
or 22.5 Mbit/s at 15 fps. Actual sizes vary with the scene. Recheck the
target if the encoder clock changes. After changing the launch settings,
reload the camera component. The HEVC plugin reads its settings when it
advertises the topic. Check packet sizes and decoded frames against BGR
at identical timestamps, then verify cadence after the Precision relay.

## Uplift standing desk

The laptop sits on an Uplift desk with four memory presets and manual
up/down travel. Desk height, lid angle and laptop position can all change.
The camera frame is `desk_camera_optical_frame`. A preset does not identify
a surveyed pose. Register every image against its own visible landmarks.
The three fixed rail tables on `/oasis/world/desks` are separate furniture.

The built-in microphone publishes on demand at `/oasis/desk/microphone`.
Host telemetry, room context and the Hallway demo stay under `/oasis/macbook`.

## MacBook Pro M2 Pro calibration

The [ROS CameraInfo](../oasis_drivers_py/config/camera_info/macbook.yaml)
describes the built-in FaceTime HD camera on this Mac14,9 at 1920×1080.
On that model, `install_oasis.sh` seeds `~/.ros/camera_info/macbook.yaml`
(or the equivalent under `ROS_HOME`) if absent. The writable local file
takes precedence. A new calibration through `/oasis/desk/set_camera_info`
updates it. Other devices and capture modes need separate calibration.

The December 23 field fit used median corners of fixed prints 0, 8 and 9
from Precision and print 2 from the native image. It jointly solved one
focal length and camera pose against the surveyed corners. The TV print
was excluded. Square pixels, a centered principal point and zero distortion
are assumptions. The fitted focal length was 1367.71 px. Corner RMS was
1.07 px. The worst residual across 153 later frames at the same viewpoint
was 2.65 px or less on prints 0, 8 and 9. Leaving one print out of the
pose fit gave errors up to 5.07 px on the omitted print.

This is a provisional single-view calibration. The prints span a narrow
vertical band. These checks do not establish off-axis distortion or metric
accuracy at other desk heights. Lens systematics are outside the reported
pose covariance. Use a multi-view checkerboard covering the frame to refine
the model. Never store the fitted camera pose as a desk preset.

The ORB settings in `oasis_perception_cpp/config/macbook_{hd,hd720,sd}.yaml`
follow the 1920×1080, 1280×720 and 640×360 Desk streams at 15 Hz. Regenerate
with `oasis_perception_py/scripts/ros_camera_to_orb_yaml.py` using
`--fps 15 --rgb 0` and the corresponding output name. First scale the
dimensions, focal lengths and principal point by 1, 2/3 or 1/3, matching
`ImageDownscaler`. Train localization reads live CameraInfo directly.

## Build and run

Run these commands in Bash at the repository root with the OASIS dependency
workspace already installed. The macOS runtime dependency installer includes
`semver` and `Deprecated` for the existing calibration consumer. The driver
uses the FFmpeg libswscale already required by the managed native build. JPEG
uses the managed OpenCV through compressed image transport.

```bash
source oasis_tooling/scripts/env_oasis.sh
set +u
source "${OASIS_DEPENDS_INSTALL_DIRECTORY}/setup.bash"
cd "${OASIS_DIRECTORY}"
colcon build --merge-install --packages-select oasis_msgs
source install/local_setup.bash
colcon build --merge-install --packages-select oasis_home oasis_drivers_cpp \
  oasis_drivers_py oasis_perception_cpp oasis_perception_py oasis_visualization \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash

python3 -m oasis_drivers.launch.fastdds ros2 run oasis_drivers_cpp avfoundation_camera --list-devices
python3 -m oasis_drivers.launch.fastdds ros2 run oasis_drivers_cpp avfoundation_camera --list-modes
# An optional UID after --list-modes restricts the listing to that device.
python3 -m oasis_drivers.launch.fastdds ros2 run oasis_drivers_cpp avfoundation_camera --ros-args -r __ns:=/oasis/desk
```

Stop the standalone process with Ctrl+C before starting the normal launch.
Start the native runtime once. It starts both the driver and perception
launchers. To check composition from a second sourced terminal, run
`ros2 component list /oasis/perception_container_macbook`. The list should
show the AVFoundation camera. On Precision, check
`ros2 node info /oasis/apriltag_detector_desk` for the raw HD image and
camera info subscriptions. Check
`ros2 component list /oasis/perception_container_vision` for
`/oasis/desk/world_camera`, `pose_landmarker_desk`, `pose_renderer_desk`
and `train_renderer_desk`. Verify a single `/oasis/desk/pose` publisher
and match its stamps against the native detections and calibration.

For camera-only diagnostics, `ros2 launch oasis_drivers_py drivers_launch.py`
starts the same container with just the webcam. CPU and memory measurements
by PID include every component currently loaded into that process.

The executable contains `NSCameraUsageDescription` in its Mach-O
`__TEXT,__info_plist` section. It runs as an ordinary linker-signed, ad-hoc
CLI executable with no sandbox, hardened-runtime flag or camera entitlement.
macOS prompts asynchronously on first use. In both the standalone and
drivers-launch tests, TCC identified `avfoundation_camera` as the requester
and `com.microsoft.VSCode` as the responsible application. If access is
denied, enable the responsible application under **System Settings → Privacy &
Security → Camera**, then relaunch. A restriction imposed by system policy
requires an administrator. The driver exits on either denial or restriction.
[Apple camera authorization](https://developer.apple.com/documentation/avfoundation/requesting-authorization-to-capture-and-save-media)

```bash
camera_bin="$(ros2 pkg prefix oasis_drivers_cpp)/lib/oasis_drivers_cpp/avfoundation_camera"
otool -l "$camera_bin" | grep -A3 __info_plist
strings "$camera_bin" | grep -A1 NSCameraUsageDescription
codesign --verify --strict "$camera_bin"
codesign -dvv --entitlements - "$camera_bin"
```

The managed macOS Fast DDS build uses its bundled Boost headers throughout.
With the default transport, local camera subscribers use shared memory and
remote subscribers use UDP over IPv4. The macOS profile reserves an 8 MiB
shared-memory segment so the sender can keep more than one 720p BGR frame
in flight.

```bash
ros2 topic info -v /oasis/desk/image_raw
ros2 topic echo /oasis/desk/image_nv12_metadata --once
ros2 topic echo /oasis/desk/image_nv12 --once --field step
ros2 topic echo /oasis/desk/image_raw --once --field encoding
ros2 topic echo /oasis/desk/image_raw/compressed --once --field format
ros2 topic echo /oasis/desk/camera_info --once
ros2 service type /oasis/desk/set_camera_info
ros2 launch oasis_perception_py calibration_launch.py
```

## Startup settings

The table lists standalone defaults. The Desk launch overrides them in
`oasis_drivers.hardware.hosts` and `DriverDescriptions.add_avfoundation_camera`.
Driver settings accept ROS startup overrides. The table identifies settings
that can be changed while the driver runs.
The compressed plugin also exposes its own codec settings.

| ROS parameter | Default | Meaning |
|---|---|---|
| `device_uid` | Empty | Select the built-in wide-angle camera. A nonempty UID selects exactly that device. |
| `width`, `height`, `fps` | 1280, 720, 15 | Even visible dimensions in pixels and positive integral target fps. The device must advertise the mode and support the rate. |
| `pixel_format` | `auto` | Prefer the active mode’s uncompressed NV12 variation, then video/full range. Set `420v` or `420f` to require that connected output format. |
| `frame_id` | `camera_link` | Shared acquisition frame for images, metadata and calibration. |
| `calibration_name` | Empty | Implicit built-in selection uses `macbook`. An explicit UID gets a reversible, filename-safe UID-specific name. |
| `calibration_url` | Empty | The manager defaults to `${ROS_HOME}/camera_info/${NAME}.yaml`. A writable `file:///absolute/path.yaml` supports a separate mode or installation. |
| `matrix_override` | Empty | Use the reported matrix, or explicitly supply the string `601` or `709` for a known SDR source. |
| `image_raw.compressed.jpeg_quality` | 80 | JPEG quality, 1–100. |
| `reliable`, `transient_local`, `qos_depth` | true, false, 1 | Image, metadata and CameraInfo delivery. The default is reliable, volatile, keep last one. |
| `image_raw.enable_pub_plugins` | raw and compressed | Enabled image_transport publisher plugin IDs, prefixed with `image_transport/`. |
| `log_statistics` | false | Log camera counters every five seconds at INFO. This setting can be changed while the driver runs. |
| `use_sim_time` | false | Enabling simulated time is rejected at startup and during operation. |

```bash
python3 -m oasis_drivers.launch.fastdds ros2 run oasis_drivers_cpp avfoundation_camera --ros-args -r __ns:=/oasis/desk \
  -p width:=1920 -p height:=1080 -p fps:=30 -p calibration_name:=macbook_1080
# Pass numeric-looking string overrides as YAML strings on the ROS CLI.
# Example: -p "matrix_override:='709'"
```

The session selects an advertised device format and frame duration under the
device configuration lock. It checks the connected output’s available formats,
sets the pixel format, starts the session and verifies the active mode/rate.
Every accepted buffer has the expected dimensions, two planes, and the exact
negotiated FourCC. Both branches use zero rotation and disabled mirroring.

## Wire data and ownership

| Relative endpoint | Payload |
|---|---|
| `image_nv12` | Raw `sensor_msgs/Image`, encoding `nv12`, visible width W, height H, step W. H rows of W luma bytes followed by H/2 rows of W interleaved U,V bytes. At 720p the payload is 1,382,400 bytes. |
| `image_nv12_metadata` | `oasis_msgs/Nv12Metadata` with the identical acquisition header. Pair messages by stamp and frame ID. |
| `image_raw` | `sensor_msgs/Image`, encoding `bgr8`, W×H, step 3W. |
| `image_raw/compressed` | Standard `sensor_msgs/CompressedImage` from the BGR transport branch. |
| `image_raw/h265` | Desk launch only. HEVC packets with the source image header. |
| `camera_info` | One `sensor_msgs/CameraInfo` per capture when subscribed. Missing, invalid or wrong-size intrinsics yield zero K with visible W×H. |
| `set_camera_info` | `sensor_msgs/srv/SetCameraInfo` served by the calibration manager in the camera namespace. |

Range comes from the delivered FourCC. Matrix, primaries, transfer and
top/bottom chroma locations come from pixel-buffer attachments with a
format-description fallback. Empty fields mean absent. Unknown reported
strings remain available verbatim. The companion message also records the
effective conversion matrix and its provenance. A matrix override leaves the
reported metadata intact. Conversion reconstructs nonlinear B′G′R′ in the
source primaries using the full/video range and BT.601 or BT.709 coefficients.
No resolution-based assumption or gamut transform is applied. An unsupported
transfer or unresolved matrix suppresses BGR/JPEG and emits a throttled
diagnostic. Native subscribers can still inspect unknown SDR interpretations. Explicitly
HDR-tagged PQ/HLG samples are rejected before packing.

The serial sample callback retains one CMSampleBuffer, maps its presentation
time, and replaces the pending sample. The worker can hold one additional
sample. AVFoundation discards late frames. The worker checks all enabled
transport subscriber counts before accessing pixels. Each required CPU read
uses a scoped read-only lock. Independent Y/UV addresses, sample dimensions
and strides are validated. Native publication copies only visible bytes into
the ROS message. Libswscale reads those same planes directly into the final
BGR vector. Mixed raw/JPEG demand shares one conversion. The plugin performs
JPEG encoding and DDS handles its own serialization and transport buffers.
Metadata-only and CameraInfo-only subscribers never request pixel access.

All images use sample presentation time. The driver converts from the session
synchronization clock to the CoreMedia host clock, samples host and ROS time
together and subtracts sample age from ROS time. Invalid/future timestamps
are discarded. Clock changes, retrograde PTS, and wall/host offset steps over
100 ms reset the mapping and flush pending samples. This timestamp measures
presentation time. Exposure start has not been characterized.
[Apple capture session clock](https://developer.apple.com/documentation/avfoundation/avcapturesession/synchronizationclock)

Session control runs on the CLI main thread. Sleep, wake, interruption,
persistent format change, disconnect and a four-second delivery stall cause
a controlled stop/reopen with the selected UID. Recoverable errors get five
retries at 1, 2, 4, 8 and 8 seconds. Thirty seconds of healthy capture restores
the budget. Set `log_statistics` to true to log captured frames, AV drops,
replacements, invalid format/PTS, outputs, conversions and last publication age
every five seconds.
The BGR count measures frames submitted to image_transport, including when
JPEG is its sole subscriber.

Shutdown removes observers, detaches and drains sample callbacks, clears the
mailbox and joins the publication worker before destroying publishers. A pending
permission completion owns only an atomic flag. The installed Fast DDS writer
is synchronous by default, with a default reliability blocking time of 100 ms.
A worker already in a middleware or codec call must finish that call. Custom
DDS settings and transport behavior affect shutdown latency.

## Validation and measurements

On the Apple Silicon MacBook, the managed packages reported sensor_msgs 5.9.4,
image_transport and camera_info_manager 6.4.10, compressed_image_transport
6.2.6, cv_bridge 4.1.0, and OASIS OpenCV 4.14.0. The package build caches
pointed to common_interfaces (checkout `ea081d8`), image_common (`1073902`),
image_transport_plugins (`fd3ce11`) and vision_opencv (`a56ad9a`). Versions
came from the installed manifests and runtime behavior was checked against the
installed libraries. The installed sensor_msgs
defines NV12 and its 1.5 storage-height scale. Python cv_bridge rejected the
NV12 encoding. The inspected JPEG publisher selects a bridge conversion before
encoding. Its subscriber decodes through OpenCV, restores the header and uses
the original encoding named in the format field. BGR through the installed
encode/decode plugins passed an automated color, layout and header round trip.

The FaceTime HD camera advertised both measured resolutions in `420v` at
15–30 fps. It delivered video-range BT.709 with BT.709 primaries and transfer,
top-field `TopLeft`, and absent bottom-field location. Live native, metadata,
BGR, JPEG and CameraInfo shared the exact header. Managed OpenCV decoded the
720p JPEG to 1280×720×3. Its mean absolute byte difference from that capture’s
BGR was 1.27. Native-only demand left the conversion counter at zero.

The table shows same-host reliable UDPv4 measurements. Each mode had a
two-second warmup and a 15-second observation. CPU is for the camera process
(100% is one core), RSS is its sampled range, and age runs from capture PTS
to the Python subscriber callback. Mixed entries list BGR/JPEG respectively.
Benchmarks include DDS, plugin and subscriber scheduling costs.

| Requested | Subscribers | Received Hz | CPU | RSS MiB | Median / maximum age ms |
|---|---|---:|---:|---:|---|
| 720p15 | None | — | 1.4% | 95–95 | — |
| 720p15 | NV12 | 15.06 | 20.5% | 99–102 | 90 / 127 |
| 720p15 | BGR | 14.95 | 43.9% | 100–111 | 102 / 236 |
| 720p15 | BGR + JPEG | 14.99 / 14.99 | 47.4% | 103–109 | 106 / 168 and 85 / 140 |
| 720p15 | 200 ms BGR subscriber | 4.80 | 46.0% | 107–110 | 127 / 193 |
| 1080p30 | None | — | 2.8% | 94–141 | — |
| 1080p30 | NV12 | 29.30 | 91.2% | 106–110 | 102 / 165 |
| 1080p30 | BGR | 18.11 | 117.3% | 115–128 | 150 / 262 |
| 1080p30 | BGR + JPEG | 16.52 / 16.58 | 117.1% | 114–121 | 153 / 243 and 122 / 165 |
| 1080p30 | 200 ms BGR subscriber | 4.42 | 106.3% | 115–121 | 195 / 501 |

AVFoundation reported zero dropped samples in both runs. The application
replacement count grew by one across the 720p subscriber sweep. At 1080p30
it reached 677 including startup. During representative five-second intervals
it grew by zero for native-only, 59–60 for BGR and 64–74 for mixed demand.
The 720p default sustained its requested rate on all three image paths.
In a separate 60-second slow-subscriber run at 720p, driver RSS stayed at
104.5–109.8 MiB and subscriber age had a 129.5 ms median and 277.8 ms
maximum. With a slow reliable subscriber still connected, the final camera
exited cleanly and the launch supervisor returned in 0.375 seconds after SIGINT.

The normal launch started the camera exactly once. The existing OASIS
calibrator consumed its BGR stream and resolved the public calibration
service. A synthetic calibration saved to an isolated ROS home and reloaded
after restarting the real driver. A physical sleep/wake retained the process,
reopened the same UID, and resumed 15 Hz acquisition with fresh timestamps.
A competing 1080p30 process changed the device mode. The 720p driver detected
the change, discarded incompatible samples, and recovered when contention
ended. Repeated standalone and supervised Ctrl+C released the camera.

Denied/restricted authorization and destruction during a pending request are
covered by automated tests. The physical permission test exercised first-run
approval without revoking an existing grant. The built-in camera cannot be
physically unplugged. The portable tests ran on macOS. A Linux build and a
physical checkerboard intrinsic solve were not exercised.

The managed C++ functional suites passed, as did the Python hardware/launch
suite, calibration-remapping tests, clang-format, Black, isort, flake8 and mypy.
The unfiltered colcon run still reported CMake lint findings in existing find
modules, ament_cpplint importing the removed Python 3.15 module
`sre_compile`, and ament_uncrustify missing its executable on the wrapper
PATH. The existing Python calibrator also aborted in its plugin teardown on
Ctrl+C after processing live BGR. The dedicated camera uses a scoped plugin
loader and exited cleanly in these tests.

```bash
# From the managed workspace used in the build instructions
colcon test --merge-install --packages-select oasis_drivers_cpp oasis_perception_cpp \
  --ctest-args -R '^test_'
colcon test-result --verbose
python3 -m pytest src/oasis_perception_py/test/test_calibration_launch.py
# While a driver is running, supply its PID and optional namespace.
python3 src/oasis_tooling/scripts/measure_avfoundation_camera.py \
  "$(pgrep -x avfoundation_camera)" --namespace /oasis/desk --seconds 15

# From the checkout root, using the repository's Python test environment
env -u PYTHONPATH .tox/py315/bin/pytest --rootdir=oasis_drivers_py oasis_drivers_py/test
```
