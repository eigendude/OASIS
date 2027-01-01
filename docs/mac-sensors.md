# Mac sensor acquisition and laptop pose

[Offline sensor and pose viewer](mac-sensors.html) · [Desk and Satellite cameras](macbook-camera.md) · [Visual measurements](camera-localization.md) · [ZUPT](ekf/ZUPT.md)

## Opt-in discovery

The native driver runs in a separate process. An enabled Darwin host uses its
ROS ID as the namespace and frame prefix. The hardware inventory opts
`macbook`, `satellite` and `datacenter` into discovery when
`OASIS_MAC_SENSORS=1` is set at driver launch. The ordinary launch remains
unchanged otherwise. Running the executable directly avoids starting any
camera. It expects `/oasis/HOST` as its namespace and the same `host` parameter.

One run loop enumerates AppleSPUHIDDevice every three seconds and opens one
matching SPU service per usage pair without seizing it. The registry ID and
open generation identify the source. Repeated HID views of a service never
supply extra measurements. External USB and Bluetooth devices, attached
displays and their light sensors are outside this match. Legacy built-in
AppleLMUController, the power manager clamshell bit and SMC channels have
separate discovery paths. A desktop needs no laptop device. Missing sensors
produce no substitute values. No firmware, power or global reporting
properties are set. Removal or a wake/clock discontinuity causes teardown
and rediscovery. A silent but successfully opened HID may remain silent.
An open event establishes access only.

The ROS-independent recorder `spu_record SECONDS [PRODUCT|all] [poll]`
accepts 1–300 seconds. It writes CSV to stdout. Without `poll` it receives
passive reports and samples supported legacy and clamshell properties.
With `poll` it also requests LAS input 1 at 15 Hz. Set `lid_poll_hz` between
0 and 30 on the node. Zero selects passive operation. The opt-in driver
launch requests 15 Hz. These are read requests, with no promise of that
cadence or fresh hardware conversions. The FIFO holds 4,096 events,
evicting the oldest on overflow. Check the cumulative counter, event
sequence, generation and status even when the resulting trace looks smooth.

## Wire contract

All topic names below are relative to the host. The versioned calibration
belongs to the host and measurement chain. Do not copy one host's calibration
to another.

| Topic | Interpretation |
| --- | --- |
| `spu/reports` | SpuReport with original bytes, service identity, clocks, status and sequence. Sensor QoS, depth 256. Open events carry the report descriptor when available. |
| `spu/health` | Last event, IOReturn, counts, receipt age, most recent valid delay in ns, FIFO and unpaired losses. One-second retained snapshot. Negative delay sentinel means unknown. |
| `lid` | JointState with one host hinge, nominal radians from closed. Poll events use receipt time. Mechanical zero and absolute accuracy need calibration. |
| `external_power` | AppleSmartBattery ExternalConnected bit on laptops, sampled every five seconds. No inference about actual power draw. |
| `clamshell_closed` | Current binary power manager observation. This flag has no angular interpretation. |
| `imu/raw` | Sensor-frame specific force including static support and angular rate in SI, orientation absent. Later source stamp of a pair, individual times retained in reports. |
| `imu/linear` | Bias-corrected base-axis angular rate, gravity-free acceleration at the IMU and T0 orientation. Zero covariance blocks indicate unknown values per Imu. |
| `laptop_state` | Shadow T0 hinge, panel and optical poses, lid and visual source stamps, velocities, biases, calibration, conditional covariance and unresolved terms. |
| `zupt_flag`, `zupt` | Base only. Reliable retained depth one flag, paired with reliable volatile depth 50 zero twist. Isotropic linear and angular diagonal blocks on both transitions. |
| `fans/rpm` | Existing room observer carries actual SMC tachometer keys when supported. System monitor owns CPU temperature and thermal pressure. GPU monitoring stays independent. |

For `input`, Mach absolute ticks convert to ns by the supplied numerator
and denominator. A realtime read bracketed by two Mach readings gives a
local anchor. Subtract the tick difference from that anchor using integer
arithmetic. `bracket_ns` describes the read interval, excluding HID latency,
wall clock error, tick quantization, filtering and sensor sample age.
The input callback stamp need not be a hardware sampling instant.
A zero, future or pre-open source is invalid. Original ticks survive.
Polls, opens and disconnects use receipt time and mark source invalid.
Do not form time differences across clock resets or lifetime changes.
The 64-bit Mach ticks had no observed wrap. Payload counters are opaque.
A gap in a best-effort subscriber can exceed the local FIFO loss count.

### Observed Mac14,9 input formats

| Product | Page / usage | Descriptor and physical evidence |
| --- | --- | --- |
| accel | 65280 / 3 | 22 bytes. Bosch BMI286. Candidate signed LE32 XYZ at 6, 10, 14. |
| gyro | 65280 / 9 | 22 bytes. Same Bosch model and part metadata. Same candidate layout. |
| wakehint | 65280 / 255 | One opaque byte. No verified relationship to wake or motion. |
| als | 65280 / 4 | Redbird, CRGB indicated. 122 opaque bytes, no verified lux, color or color temperature scale. |
| las | 32 / 138 | MagAlpha MA781. ID 1 followed by a 9-bit little-endian angle. Reject outside the laptop range 0–180 degrees. See the input ID survey below. |
| devmotion6 | 65292 / 5 | 108 opaque bytes. Candidate derived motion service. No known quaternion, gravity, bias, rate, quality, axis or reset convention. |
| cma | 65292 / 1 | Five opaque bytes. Activity-related patterns are under study. Never grants rest or a second motion observation. |
| als-temp | 65280 / 5 | TI TMP108 matching metadata. 14 opaque bytes. No verified thermal sample or IMU thermal coupling. |

For a bounded, read-only inspection, run `spu_record 8 las inspect`.
This selects only LAS, polls the input IDs below at 5 Hz and preserves
each response separately. ID 6 is output-only and is never requested.
The normal recorder and ROS node poll only ID 1 when configured.

| LAS ID | HID usage | Declared width in bits | One observed input in hex, including ID |
| --- | --- | ---: | --- |
| 1 | 0x047f | 9 | 01 59 00 |
| 2 | 0x030b | 8 | 02 27 |
| 3 | 0x0307 | 32 + 8 | 03 74 4a f0 01 00 |
| 4 | 0x0303 | 8 | 04 02 |
| 5 | 0x0484 | 8 | 05 02 |
| 7 | 0x0545 | 50 | 07 b3 22 00 00 |
| 8 | 0x0546 | 8 | 08 00 |

ID 7 declares a maximum of 36000 and exponent −2, but supplies four
payload bytes against the descriptor's 50 bits. The little-endian code
8883 is consistent with the adjacent nominal 89° at ID 1. Forty
successive ID 1 polls returned 89°, while the corresponding ID 7 codes
ranged from 8883 to 8896. A single opening cannot establish accuracy,
scale, sign or tracking over travel.
The dashboard exposes the raw code. It cannot provide a second hinge
measurement or justify reporting hundredths of a degree as precision.
Meanings and calibration of the remaining fields are unresolved.

The vendor descriptors give byte counts, not engineering fields. The
legacy LMU poll records its two native unsigned 64-bit scalar results in
little-endian order. Report the two codes together. Neither their
independence nor an illuminance conversion is established.

The battery poll also retains raw `charging` and `external_power` bits.
`battery_voltage`, `battery_current`, `battery_instant` and
`battery_temperature` carry Voltage, Amperage, InstantAmperage and
Temperature when readable as signed 64-bit little-endian integer codes.
These register reads are neither simultaneous nor calibrated SI telemetry.
In particular an externally powered computer can draw power with no
measurable battery current. Battery capacity codes differ by platform.

### Reference review

The MIT [Python reader](https://github.com/olvvier/apple-silicon-accelerometer/blob/main/macimu/_spu.py),
[Swift reader](https://github.com/junwatu/macimu/blob/main/Sources/MacIMU/IMU.swift)
and [Go worker](https://github.com/taigrr/apple-silicon-accelerometer/blob/main/sensor/worker_darwin.go)
were reviewed as protocol leads. Each uses reporting/power property writes
and decimation. Python also retains timed samples, Swift wraps acquisition
in an IMU API, and Go sends reports through shared memory. Their shared
layout assumptions are one lead. The candidate Q16 scales are g and deg/s,
with unverified signs and axes here. Client software attitude estimation
cannot validate an Apple fused payload. This driver uses its own
[IOHIDDevice](https://developer.apple.com/documentation/iokit/iohiddevice_h_user-space)
implementation and does not copy the reporting changes. Native macOS SDK
headers mark CMMotionManager and CMMotionActivityManager unavailable.

## Shadow localization

The estimator takes only the visual `/oasis/desk/pose` on MacBook, or
`/oasis/HOST/pose` elsewhere. The visual pipeline joins fixed mapped tags
and native camera intrinsics at exposure. Its T0 pose already includes
survey alignment and may include temporal smoothing and the vertical
travel model. Neither the visual twist nor the published prediction nor
any output of this estimator is another pose input. No train measurement
topic or registration state changes.

A named calibration and an actual accel/gyro pair are required before
the node creates the visual subscription or advertises IMU, state or
ZUPT. No validated IMU calibration ships for these Macs. Leave
`calibration` empty for normal discovery. To use a separately reviewed
calibration, supply its version as `calibration`, the matching
`calibration_host`, and the following ROS parameters.

* `base_from_imu` and `panel_from_optical` are proper 3×3 rotations in
  row-major order. `hinge_to_imu_m` and `panel_lens_m` are vectors from
  the hinge in base and panel metres. `mechanical_zero_rad` adds to
  nominal opening. `specific_force_per_code` and `angular_rate_per_code`
  are signed m/s² and rad/s per raw count.
* `angle_error_rad`, `force_error_mps2`, `rate_error_rads` and
  `sync_error_s` are positive calibration and drift allowances. Set
  `calibrated_lid_receipt` only if this budget covers polled sample age.
  Default inertial processing accepts only timestamped angles.
* `rest_speed_mps` and `rest_rate_rads` are the largest unresolved base
  speeds accepted for the particular experiment. Supply all ten
  [detector thresholds, dwells and covariance parameters](ekf/ZUPT.md).
  There are no inherited vehicle defaults. Calibrate against independent
  rest and motion intervals, including constant translation.

Base +X is along the hinge to the user's right, +Y up from the keyboard
and +Z toward the keys. The origin is the hinge centre. For opening a,
panel rotation is base rotation times Rx(π/2 − a). The visual optical
rotation and panel extrinsic recover panel attitude and the lens offset
gives the hinge origin. Reverse the rotation for base attitude. Anchor at
exposure and replay bounded inertial increments. The midpoint body rate
propagates rotation. Subtract gravity and tangential and centripetal
lever accelerations before propagating hinge translation. The new panel
and lens follow from that base and current angle. The optical forward
vector gives downward tilt as asin of its negated T0 Z component.

This short-horizon estimator favors direct visual reanchoring over an
error-state EKF. An EKF would need identified process noise, temporal
correlations between visual fits, camera synchronization and mounting
uncertainty. Those are unresolved. The current method preserves one
visual anchor and transports the full fixed-axis covariance to the hinge
and back. A finite difference of successive hinge positions seeds velocity.
The extrapolated newest position has coefficient 1 + t/Δ, the old position
−t/Δ. Bound unknown correlation by a weighted matrix sum with weights
1 + t/Δ and 1 + Δ/t on the respective transformed covariances. Treat
bias and timing as coherent scenario errors over the prediction interval.
The reported matrix is conditional. It excludes unresolved lens, survey,
time, acceleration model and mounting errors and cannot certify accuracy.
Velocity, biases and rate are diagnostic estimates without calibrated
covariances. Startup velocity is unknown. A new anchor may visibly correct
the short prediction. No independent heading survives loss of vision.

The existing ZuptDetector receives gravity-compensated force and angular
rate. Enter and exit dwell operate in elapsed source time. In addition,
require four or more visual base fits spanning at least 200 ms within
500 ms and a fresh endpoint within 135 ms. Include position and rotation
spread at both endpoints in the excursion test. A speed below the selected
resolution can still be missed. Typing, speaker vibration and impacts may
veto rest. A quiet desk in motion cannot be distinguished by the IMU alone.
When supported, zero base velocity and learn gyro bias and the observable
gravity-parallel acceleration bias slowly. Correct pitch and roll toward
measured up. Never transfer the constraint to the optical centre. No CMA
code can create confidence. Invalidate on bad inputs, reordered IMU,
clock change, publisher change or FIFO loss. A 40 ms IMU gap resets the
tracker and releases a retained true flag with a weak zero twist. Require
lid age at most 100 ms and expire visual support after 200 ms. Only
source-stamped twist measurements within their lease are evidence.

## Hallway

Set `articulated_laptops` on the Hallway renderer only for a reviewed
comparison. Off by default. Hallway uses the latest covered
entry from `/oasis/world/cameras`. A withdrawal or a camera epoch change
takes priority over any buffered estimate. Articulation requires the
original measured exposure in that history and its matching CameraInfo.
A shadow prediction must use that same visual anchor. The driver itself
still uses only the independent visual pose. Interpolate the hinge and
opening together and recompose the camera. Never interpolate across
generations or use a future-only sample. Without that estimate, an
encoder observation within 100 ms can disambiguate the visual Desk pose
using the nominal GLB mount. The nominal path has no mechanical zero
correction or optical extrinsic calibration. A changing lid can move the
camera while leaving the model base fixed.

For Satellite the independent input is
`/oasis/satellite/independent_base_pose` (PoseWithCovarianceStamped, T0
from the Satellite hinge in its own base axes). Only a valid base at the
same real exposure and compatible lens geometry supports inference.
Project the camera forward vector into the base YZ plane and infer
opening from that direction. A one-centimetre lens residual and its
corresponding axis tolerance are display rejection tests. No independent
base source is assumed. Without support both models retain the legacy
visual solver and expiry. An inferred angle is never republished as an
encoder. The two models keep separate assets, lens histories, guides and
depth tests for the live and orbit eyes.

## Installation and rollback

For a standalone Intel recorder cross-build from the repository root,
use an explicit Ventura deployment target. This requires the Apple SDK
and no ROS installation. Running the recorder is a separate bounded
hardware test on the identified host.

```bash
out="$(mktemp -d)"
xcrun clang++ -std=c++20 -arch x86_64 -mmacosx-version-min=13.0 \
  -Ioasis_drivers_cpp/src -framework CoreFoundation -framework IOKit \
  oasis_drivers_cpp/src/imu/spu/{Reader,Decode}.cpp \
  oasis_drivers_cpp/src/nodes/SpuRecord.cpp -o "$out/spu_record"
```

For the ROS build, use an isolated workspace from the repository root on the Mac.
Use the fleet maintenance marker and check study and deployment windows.
Never replace an installed runtime to run a shadow test.

```bash
# Start a subshell without an existing workspace overlay.
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH
unset DYLD_LIBRARY_PATH DYLD_FALLBACK_LIBRARY_PATH LD_LIBRARY_PATH
unset ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION CYCLONEDDS_URI
source oasis_tooling/scripts/env_oasis.sh
set +u
source "$OASIS_DEPENDS_INSTALL_DIRECTORY/setup.bash"
export ROS_DOMAIN_ID=193 ROS_AUTOMATIC_DISCOVERY_RANGE=OFF
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS FASTDDS_DEFAULT_PROFILES_FILE
unset FASTRTPS_DEFAULT_PROFILES_FILE
root="$PWD"
out="$(mktemp -d)"
cd "$out"
export ROS_HOME="$out/ros" ROS_LOG_DIR="$out/log/ros"
export CCACHE_DIR="$out/cache" XDG_CACHE_HOME="$out/cache"
colcon build --merge-install --executor sequential \
  --base-paths "$root/oasis_room_msgs" "$root/oasis_msgs" "$root/oasis_drivers_cpp" "$root/oasis_visualization" \
  --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release \
  "-DCMAKE_INSTALL_RPATH=$out/install/lib;$OASIS_DEPENDS_INSTALL_DIRECTORY/lib;$ROS2_INSTALL_DIRECTORY/lib;$OPENCV_INSTALL_DIR/lib" \
  -DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON ${ROS2_PYTHON_CMAKE_ARGS}
source install/local_setup.bash
export DYLD_LIBRARY_PATH="$out/install/lib:$DYLD_LIBRARY_PATH"
colcon test --merge-install --executor sequential \
  --base-paths "$root/oasis_room_msgs" "$root/oasis_msgs" "$root/oasis_drivers_cpp" "$root/oasis_visualization"
colcon test-result --verbose
install/lib/oasis_drivers_cpp/spu_record 10 all poll >capture.csv
```

Confirm the new install leads the loader path before running the node.
A previously sourced OASIS release may have a library with the same name
that predates these message types. Start the opt-in reader alone with
`install/lib/oasis_drivers_cpp/mac_sensors --ros-args -r __ns:=/oasis/macbook -p host:=macbook -p lid_poll_hz:=15`.
Stop with SIGINT. Do not launch the full driver graph for isolated work.

Keep requested evidence before cleaning the disposable tree. No ROS
participant is needed for recording or replay. A later authorized release
should build matched messages, driver, Python launch and renderer, check
the installed paths and library linkage, and verify each host independently
before enabling its flag. Keep existing sensor, camera and train consumers
on their original topics. To withdraw, disable the renderer parameter,
unset the launch opt-in and restore the previous matched install at the
next authorized service transition. Close standalone readers normally.
No system sensor settings need restoration.

## Offline comparison

Run `laptop_replay CALIBRATION EVENTS >comparison.csv` and open the
[viewer](mac-sensors.html). Load one or more capture and comparison CSVs.
Select a trace and scrub or zoom. Click a point's time to inspect the
nearest source row. The viewer uses integer nanoseconds before differencing.
It does not align unrelated sessions.

The replay calibration is whitespace-separated numeric SI data in order
of lens vector, lever vector, base-from-IMU matrix, panel-from-optical
matrix, zero, angle/force/rate/time allowances, rest speed and rate, then
detector gyro enter/exit, accel enter/exit, stationary/moving dwell,
stationary linear/angular sigmas and moving linear/angular variances.
Input vectors have three values. Matrices are row-major. Use one event
per line in original arrival order with integer Unix nanoseconds.

```text
imu stamp lid_stamp opening_rad force_xyz gyro_xyz
visual exposure position_xyz rotation_3x3 covariance_6x6
reset stamp
```

Visual rows need a full positive definite covariance and a retained IMU
bracket. Unaccepted observations and unsupported intervals stay visible.
Do not independently combine Apple motion with its underlying IMU. Do not
convert vendor bytes into replay SI data without a validated calibration.
