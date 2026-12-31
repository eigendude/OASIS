# Station travel handoff review

This is an offline contract exercise. Build this directory independently.
The regular native build does not include it. It installs no hook, service,
reader, publisher or consumer. Keep the current protection submissions,
optical record layout, camera generation and owner intact.

## Reproduce

Use CMake with the project's OpenCV, nlohmann_json and Python 3. From this
directory with a fresh build directory in the existing fleet state area,
run the following commands inside the node's activity wrapper.

```sh
out="$HOME/.local/state/oasis/station-native-travel-20261231/build"
cmake -S . -B "$out" -DCMAKE_BUILD_TYPE=Release \
  -DOpenCV_DIR="$HOME/Documents/oasis/ros-ws/cv/install/lib/cmake/opencv4"
cmake --build "$out" --parallel 3
ctest --test-dir "$out" --output-on-failure
"$out/evidence-test" print
cd "$HOME/Datasets/Train/Vision/20261231T034405Z-Station-track/axis/reader/live"
"$out/travel-archive" *.bin
```

The first fixture uses artificial texture, stamps, IDs and support to
exercise the complete handoff. Output is one synthetic received record.
The second reads original packed images, runs the pinned native detector
once per frame and exercises the unbound channel with a zero handle.
The 16 retained bursts contain 720 frames, zero adjacent pairs, zero
observations from that pinned panel detector and zero motions. Subsampling
an archive cannot establish a camera drop. Preserve this negative result.
The review must never turn an archive into a new stationary lock.

## Proposed boundary

The existing single optical reader would offer a crop only after its
authoritative submissions. The caller supplies its existing panel result
and the independent stationary-lock witness for that exact exposure.
Session construction is outside the reader loop. Each instance owns one
immutable registration, mapped to a unique positive process-local handle.
The handle never travels. Compare the full revisions, including boot,
publisher, generation, survey, camera, parent, held mount and track. The
pinned parent must match the detector and projection used for this build.
It has no automatic migration to a new registration. No pose can be
borrowed from a previous exposure.

An absent proof, failed rail verdict, stale or repeated exposure or busy
slot invalidates pending work and breaks continuity. A single worker
copies the slot before processing so the reader never waits. Only the
96 × 96 native Y crop and metadata enter the slot. The process that owns
the source calls offer and retire in order. Retirement is irreversible.
A change of boot, writer or registration requires new objects at both ends.

The worker serializes a draft JSON envelope for review. Feature records
carry x0, y0, x1, y1, patch error and round-trip error in pixels. The
motion interval uses sensor nanoseconds. Header and receipt times are
integer ROS nanoseconds. The two proof digests refer to retained support,
residuals and uncertainty artifacts. Their validity must be checked by
the independent optical authority. Panel positions describe contact
geometry only. The row-major 2 × 2 matrix propagates a shared conditional
pixel scale into displacement and velocity. Absolute covariance stays
unknown, as do unqualified clock, placement and calibration effects.

The consumer needs independent, current support for both endpoints and
the matching sender identity from transport. Recheck expiry at use, even
if a record passed earlier. Withdraw support on loss or retirement and
do not reuse a previous coordinate. An empty result gives no evidence
of displacement, rest, occupancy or clearance. There is no control output.

A release would still need a reviewed lock producer, correct calibration,
verified transport identity, explicit loss and withdrawal delivery, Pi
timing and protection checks and a matched consumer transition. The draft
does not qualify rail clearance or a moving trial.
