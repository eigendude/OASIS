# MediaPipe component check

The Hallway launch loads two instances of
`oasis_perception::PoseLandmarkerComponent` into the perception container.
On Cinder the HD stream runs the full body, face and hand models on the
Intel GPU. SD uses the lite body model on the CPU. Each component starts
reading raw images when either output has a subscriber. Both topics under
`/oasis/hallway/sd` and `/oasis/hallway/hd` preserve the input image header.

- `pose_landmarks` carries the body landmarks for existing subscribers.
- `combined_pose` carries `oasis_msgs/msg/CombinedPoseArray`. Each detected
  body gets its own face and anatomical left and right hands in normalized
  image coordinates. Missing parts have empty arrays. Each model has a
  separate depth origin. The ordering matches the body messages for the
  same image and does not imply stable tracking IDs across frames.

On the MacBook the full Metal landmarker and renderer share
`/oasis/perception_container_macbook`. Both subscribe to the 1920×1080
BGR frames on `/oasis/macbook/image_raw`. Kodi consumes the RGB overlay
on `/oasis/macbook/demo/macbook/pose_image` using raw image transport.
A custom Fast DDS SHM transport needs room for multiple 6,220,800-byte
frames. The native MacBook profile uses a 32 MiB segment.

The adapter and Python wheel are built together by
`oasis_tooling/scripts/build_mediapipe.sh`. Rebuild the message package
and both perception packages after installing the adapter. To run the
previous body-only Python workers on Hallway, set `OASIS_POSE_BACKEND=python`
in the launch environment. Unset it to return to C++.

## Run the integration test

From the OASIS checkout in a shell with the built ROS overlay sourced,
run this block. The private Fast DDS profile limits discovery to this host
and accommodates the 3.83 MB two-person input. It only applies to the test.

```bash
(
  set -e
  work=$(mktemp -d)
  trap 'rm -rf "$work"' EXIT
  curl -fsSL 'https://storage.googleapis.com/mediapipe-assets/male_full_height_hands.jpg?generation=1692651585540897' -o "$work/person.jpg"
  echo "8a7fe5be8b90d6078b09913ca28f7e5d342f8d3cde856ab4e3327d2970b887f8  $work/person.jpg" | shasum -a 256 -c -
  export ROS_DOMAIN_ID=168 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  export FASTDDS_DEFAULT_PROFILES_FILE="$PWD/oasis_perception_cpp/test/pose/fastdds.xml"
  python3 oasis_perception_cpp/test/pose/check_composition.py "$work/person.jpg"
)
```

To test Metal on the MacBook or WebGPU on Cinder alongside a CPU instance,
add `--gpu` to the Python command. Check for `GPU Metal` in the Mac log.
On Cinder, set `EGL_PLATFORM=surfaceless` and check the hardware Vulkan
adapter in the LiteRT log. The build verifies the GPU plugin against the
pinned LiteRT object ID. Rebuild `oasis_perception_cpp` after installing
the plugin so the Mac ROS environment can find it.

The test loads a downscaler and both pose models into one
isolated events-cbg container. It checks single, side-by-side and blank
frames, including landmark counts, wrist and nose associations, body
compatibility and timestamps. It then unloads all components and checks
that the process shuts down cleanly.
