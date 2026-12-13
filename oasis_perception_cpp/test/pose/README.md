# MediaPipe component check

The Hallway launch loads two instances of
`oasis_perception::PoseLandmarkerComponent` into the perception container.
SD uses the full body model and HD uses the lite body model. Both use the
CPU by default. Each starts reading raw images when either output has a
subscriber. The two topics under each of `/oasis/hallway/sd` and
`/oasis/hallway/hd` preserve the input image header.

- `pose_landmarks` carries the existing body messages for the overlay.
- `combined_pose` carries `oasis_msgs/msg/CombinedPoseArray`. Each detected
  body gets its own face and anatomical left and right hands in normalized
  image coordinates. Missing parts have empty arrays. Each model has a
  separate depth origin. The ordering matches the body messages for the
  same image and does not imply stable tracking IDs across frames.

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

The test loads a downscaler, Hello World, and both pose models into one
isolated events-cbg container. It checks single, side-by-side and blank
frames, including landmark counts, wrist and nose associations, body
compatibility and timestamps. It then loads another Hello World instance,
unloads all components and checks that the process shuts down cleanly.
