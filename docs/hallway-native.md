# Native Hallway optical measurements

Cinder runs one Kinect bridge. Its mirrored HD BGR8 image and registered
QHD 16UC1 optical Z in millimetres feed the [Hallway component](../oasis_visualization/src/nodes/hallway_native.cpp)
in the same process. The color republisher, AprilTag detector, metric
compressor and renderer continue to own their outputs. Loading the
component creates no camera, codec, registration pass or control client.
A subscription can create demand for the bridge image even without video
readers. Color and depth can be loaded and withdrawn independently.

## Interface

Use the [native receiver](optical-smoothing.md) with
`/nas/optical/hallway`, a volatile best-effort String of depth eight.
The wire version is `oasis.hallway.optical/1`. Source 2 uses
`/oasis/hallway/hd/image_color` and `hd/camera_info`. Source 8 uses
`/oasis/hallway/qhd/image_depth_rect` and `qhd/depth_camera_info`.
Both require the identical image and info stamp and
`kinect2_rgb_optical_frame`. K must match the camera used by registration,
scaled by one half on the rectified grid. Reject distorted registered Z.
Original SD depth uses a different grid and optical frame. Never put it
through this detector as registered depth.

The Kinect bridge calls the ROS clock after acquiring each SDK frame set.
`exposure_ns` and `sensor_ns` preserve that integer Unix stamp. Hardware
ticks, shutter midpoint, aperture, readout and clock offset remain
unresolved. A producer generation is component start time. Sequence counts
input callbacks. It cannot establish absence of losses before the callback.
Keep the receiver GID as well. The component hashes K, D and grid dimensions,
the installed geometry and frozen background separately. The supplied
track digest identifies the surveyed track in the active configuration.

`receipt_local_ns` is producer callback receipt. `available_mono_ns`,
`start_mono_ns` and `done_mono_ns` bracket local queuing and search.
Thread CPU covers detection. `done_ns` is its ROS completion, retained on
a subsequent confirmation of the same search. `publication_ns` starts
serialization on a separate worker. Measure send, receipt, incorporation
and controller use at the respective consumers. Keep the original UTF-8
payload. A revision references its exact predecessor by SHA-256 on the
same sensor, publisher lifetime, sequence and exposure. Deduplicate the
legacy and original representations by source and original stamp in the
same camera epoch. Discontinuous hardware evidence is possible even when
the callback ordinal is consecutive. No continuous hardware claim is made.

## Reading one row

- Color evaluates both projected faces in the existing independent 12 mm
  survey sweep, with 2 mm refinement of disjoint peaks. It reads BGR at
  each probe directly. The 126 `xy_bgr` tuples per retained stripe hold
  integer x, y and B, G, R values, including the exterior checks. Each
  column goes from the lower yellow wall through the dark band to the roof
  clearance check. `body_px` describes both side faces. Do not equate the
  projected midpoint with a measured centroid.
- Depth uses the [2i2 changed shell](../oasis_visualization/src/train/metric.cpp).
  `surface` retains missing, hidden, inconsistent, stable, foreground,
  emerging, side, roof and end evidence and the supported absolute Z
  residual in metres. The independent current-pose `volume` modes and
  12 mm `corridor` survive an incompatible or absent frozen background.
  The component records the first compatible pose in `background_pose_ns`.
  A displacement, registration restart, malformed trace or incompatible
  pose ends that binding for this instance. A measured moving pose cannot
  be held to a later depth exposure. Recheck the field against the new
  registration epoch before loading a fresh depth component.
  Volume modes have unresolved identity. Never promote volume modes to changed
  votes. A missing strip cannot veto color. Zero coverage is unknown.
  Low matching support with high coverage and little obstruction is
  evidence against occupancy. Examine the three fractions together.
  Set `compact=false` for full precision. The compact base64
  `corridor_u8` has at most half a code of rounding per fraction.
- `candidates` are alternatives for the T0 rear position in metres along
  the surveyed loop. `score` ranks detector matches. `variance_m2` is the
  squared conditional search scale, without external calibration as a
  statistical error. `shared_m` is an allowance. Never reduce a shared
  term by the number of frames, returns or cameras. Preserve the full T0
  camera covariance in translation and fixed-axis rotation order, the
  survey XYZ covariance, shared support clock, scale, construction error,
  multipath and missing body length. The registered field itself reuses
  the same rays. Do not add the same pose covariance again as independent
  noise. The fixed-mount age expansion is a reachability allowance.
- Join the independent registration trace by RGB stamp. A confirmation
  cannot renew independent support. Only the explicit prediction path
  can supply a predicted color preview. It expires or retracts, never
  becomes an independent fix. Depth may use a measured prior up to
  135 ms old within 250 ms of independent support. An early peak is
  provisional until a consecutive later registration closes the interval.
  Re-evaluate a nearer causal pose. A gap, displacement or contradiction
  suppresses the hold. Conditional misses remain local until closure.
  Preserve rejected rows separately from exact misses.

## Persistent Cinder services

The [service template](../oasis_visualization/scripts/oasis_hallway_native@.service.in)
and [loader](../oasis_visualization/scripts/hallway-native.sh) start an
independent instance for each qualified channel. The enabled perception
unit wants each enabled instance. Each waits for the existing camera
manager and its codecs. Stopping perception also stops these instances.
Starting an instance alone cannot start perception or open a camera.
Both instances serialize inventory changes with the same lock.

Keep the following in a private, persistent release directory owned by
the perception account. Use the coordinated guard for staging, enabling,
recovery and verification on the executing host.

- Store the full commit in `revision` and the approved T0 digest in
  `track`. Retain the matching `src/oasis_visualization/config` inputs.
  Build in isolation into `install`. Use a reviewed SHA-256 manifest
  named `verified` for `install/lib/libhallway_native_component.so`.
  Verify linkage against the running manager's environment.
- Set the package key to `oasis_hallway_` followed by the first ten
  characters of the commit. The `component.index` file contains
  `oasis_visualization::HallwayNative;lib/<key>.so`. In the active
  visualization prefix link `lib/<key>.so` to the absolute plugin
  path and `share/ament_index/resource_index/rclcpp_components/<key>`
  to the absolute index. Never replace a different target. Recheck these
  links and both calibration files when moving the runtime overlay.
- Install the script in the release directory. Substitute the service
  account and absolute directory for `@USER@` and `@RELEASE@` in the
  template. Verify and install the rendered unit under
  `/etc/systemd/system/oasis_hallway_native@.service` and reload the unit
  definitions. Enable the qualified instance with
  `systemctl enable --now oasis_hallway_native@color.service` or
  `systemctl enable --now oasis_hallway_native@depth.service`.
  Check both the boot dependency and the live component. A completed
  oneshot alone cannot establish continuing delivery.
- Match the service invocation, manager PID and component ID against
  `color.owner` or `depth.owner`. Verify the mapped inode and digest,
  one GID per source, fresh registration and the actual receiver policy.
  Reconcile startup drops before evaluating gaps. Loading the frozen
  field can take several seconds. Keep changed evidence disabled after
  an incompatible epoch. Missing identity never vetoes color.
- For recovery, coordinate per-source legacy fallback at the tracker.
  Disable just the affected instance with `systemctl disable --now`.
  The stop action checks ownership and unloads its exact ID. It cannot
  adopt a different perception lifetime. Confirm the other source and
  original services are healthy. Restore with the matching enable
  command and verify the new publisher lifetime at the receiver.
  Retain the release and both registry links while either instance
  depends on them.

## Isolated qualification without installed instances

Use the existing maintenance handoff and host guard. Check the installed
geometry, component index, original service invocation and sibling IDs.
Build the package with its matching messages in the managed ROS environment.
The default launch loads neither worker. With the verified package visible
to the running component manager, load one channel at a time. Example
for color, from the management shell on Cinder with the overlay sourced
and the verified digest in TRACK_SHA256, inside the guard

```sh
ros2 component load /oasis/vision_container_nas oasis_visualization \
  oasis_visualization::HallwayNative --node-name hallway_color_native \
  --node-namespace /oasis/hallway -e use_intra_process_comms:=true \
  -p source_id:=2 -p track_sha256:="$TRACK_SHA256"
```

For depth use name `hallway_depth_native` and source 8. Reconcile actual
component IDs and parameter values. Check that image delivery is local,
the expected binary is mapped, registration is fresh, publisher lifetimes
match, and the receiver preserves both stamps and the parent chain. Watch
cumulative drops, sequence gaps and missing metadata. Each worker keeps at
most eight ingress images and eight waiting images after draining, 64
metadata rows of each type, 32 traces and 16 output rows. It drops oldest
ingress on overload and expires joins after 250 ms of local waiting.
Slow publication can lose a row. Never infer a confirmed position from a
broken revision chain. A new component lifetime requires a new receiver
profile.

For manual qualification rollback stop forwarding the corresponding channel and unload only
the matching component ID with `ros2 component unload`. Re-read the
component inventory and confirm original image, metric codec, camera
diagnostics, recording, tracker decisions and Kodi submission stamps.
A loader can retain the library mapping after unload. Check that the
publisher and graph endpoints actually disappeared. The original tracker
remains authoritative throughout shadow operation.
