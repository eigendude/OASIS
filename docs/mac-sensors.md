# Mac sensor acquisition and laptop pose

[MacBook fixed-lag comparison](mac-fusion.md) · [Offline sensor and pose viewer](mac-sensors.html) · [Desk and Satellite cameras](macbook-camera.md) · [Visual measurements](camera-localization.md) · [ZUPT](ekf/ZUPT.md)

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
produce no substitute values. The ordinary driver changes no firmware, power or
global reporting properties. Removal or a wake/clock discontinuity causes teardown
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
| als-temp | 65280 / 5 | TI TMP108 matching metadata. 14 opaque bytes. 1 Hz inputs with targeted activation. No verified thermal scale or IMU thermal coupling. |

For a bounded, read-only inspection, run `spu_record 8 las inspect`.
This selects only LAS, polls the input IDs below at 5 Hz and preserves
each response separately. ID 6 is output-only and is never requested.
Ordinary polling and the ROS node request only ID 1. For an offline
comparison, `spu_record 30 all paired` reads ID 1 then 7 at 20 Hz. These
are sequential read completions, without a hardware conversion time.
Never count them as independent observations.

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

### Bounded Mac14,9 activation

The normal driver and recorder never write reporting properties. There is
a separate, uninstalled Darwin build target behind
`-DOASIS_MAC_SPU_EXPERIMENT=ON`. It is specific to the tested host
configuration. The passive reader continues to discover by capability.

In an authorized quiet window, inventory both AppleSPUHIDDriver and
AppleSPUHIDDevice. Keep per-boot registry IDs, built-in and transport
flags, usage pairs, intervals, power and reporting keys (including
absence), restriction state, debug event counts and Mach timestamps.
Retain a passive baseline with a separate unprivileged recorder extending
through cleanup. Exclude another writer or any existing target stream.
Never infer exclusive ownership from a visible interval of zero.
The Mac14,9 tests found the following.

* Both timestamped IOHIDDevice and ordinary report callbacks using
  manager discovery could open the endpoints. Without activation the
  second reader got 25 ALS, 5 LAS and 4 CMA inputs in five seconds and
  zero motion inputs. Raw motion appeared in the unchanged first reader
  when a different process set **only** the driver `ReportInterval`
  in microseconds. This is shared service state. A device-open result,
  the device's visible 8000 µs value and a successful write alone cannot
  establish a stream. No elevated account or security changes were needed.
* The separate tool takes `spu_experiment PRODUCT DRIVER_ID HZ SECONDS`.
  Use the exact local **driver** entry, never an ID copied from a trace.
  It checks hardware, class, identity, native usage and non-root access,
  listens first, refuses unknown or nonzero intervals and bounds duration
  to 1–180 seconds. Accel and gyro requests are 50/100/200/400/800 Hz.
  The devmotion6 diagnostic also accepts 125 Hz. The separate als-temp
  experiment allows only 1 Hz. No other service is writable.
* A second process in its own process group rechecks the original
  interval and acknowledges readiness before the write. Normal exit
  restores it explicitly. Timeout or an unexpected disconnect invokes
  watchdog restoration. Unexpected readback prevents overwriting a
  different visible value. The registry can continue to show **zero**
  during delivery, so an invisible concurrent writer cannot be ruled out
  in software. Never depend on process close or assume persistence across
  a reboot. Simultaneous loss of both helpers or service removal needs
  independent inspection.
* Check return codes and registry identities after cleanup. Watch for
  continuing input in the independent recorder, and compare successive
  driver `DebugState` counts and last-event times until stable. Allow for
  delayed shutdown. Check ALS, LAS and CMA continue and have no new
  errors. In an abrupt parent-termination test the watchdog restored
  zero after 30 accel events and a subsequent five-second recording
  contained 25 ALS, 5 LAS, 4 CMA and no IMU inputs.
* `SensorPropertyReportingState` and `SensorPropertyPowerState` had
  no readable originals on the targets. No trial set either. No feature
  or output reports, client seizures, persistent helpers or firmware
  changes are part of the experiment. Stop if the initial conditions,
  restoration or coordination requirements cannot be established.

The [Rust implementation](https://docs.rs/macbook-motion/latest/src/macbook_motion/lib.rs.html)
also writes those two keys and a 20000 µs interval to every SPU driver.
It uses usage matching, an ordinary report callback and a cached gyro
when emitting acceleration. Its write loop does not verify each result
or restore originals. As with the other three references, neither the
broad writes nor its sample alignment are necessary to reproduce the raw
signals here. The [registry setter](https://developer.apple.com/documentation/iokit/1514882-ioregistryentrysetcfproperty?language=objc)
acts on the selected entry. Scope and effective rates above are from
measurements on this machine.

### MacBook physical observations, 2027-01-01 UTC

This local Mac14,9 run used macOS 27.0.1 (26A434). Scope is the
built-in SPU on this boot. The Intel laptop and desktop were outside
the activation experiment. Their independent discovery and calibration
remain unchanged. Never carry over a registry ID, scale or alignment
between computers.

| Requested Hz | Accel / gyro Hz | Median callback lag ms, A / G | Median nearest separation ms | Accepted pairs | Source gaps A / G |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 50 | 49.996 / 49.996 | 4.03 / 4.02 | 5.00 | 0 | 0 / 0 |
| 100 | 99.99 / 99.99 | 4.02 / 2.78 | 3.75 | 495 | 0 / 0 |
| 200 | 199.88 / 199.98 | 8.12 / 5.52 | 2.50 | 993 | 1 / 0 |
| 400 | 399.96 / 399.96 | 6.84 / 6.83 | <0.001 | 1984 | 0 / 0 |
| 800 | 799.53 / 799.93 | 5.81 / 5.81 | <0.001 | 3968 | 1 / 0 |

These are short, separate five-second runs, with unmatched start and
end samples. Gaps exceed 1.5 requested periods. Rates use first to last
source timestamp. A gap need not indicate a dropped report. Consecutive
LE16 prefixes advanced by 16/8/4/2/1 modulo 65536, including across the
long timestamp gaps. The lag is HID timestamp to callback, excluding
unknown sensor filtering and conversion. At 400 Hz p95 was 9.61/9.55 ms.
Prefer **400 Hz for the next shadow experiment** given close timing,
headroom and half the input volume of 800 Hz. The one-sample cache lost
burst members. On these same traces the bounded matcher recovered 1984
of 1988 gyro reports at 400 Hz and 3968 of 3968 at 800 Hz. Do not widen
the timing gate to rescue the out-of-phase 50 Hz run.

The separate 17 s quiet run (200 Hz) had 3400 accel and 3392 gyro
reports. Accel means were (−25.9, 178.6, −63780.7) counts, sample SD
(41.3, 61.6, 48.8) and step GCD 1. Gyro means were (−3532, −12933,
4984) counts, SD (5243, 5008, 6710), step GCD 4000. Under the candidate
Q16 scale these are −0.054, −0.197 and +0.076 deg/s at rest, with
0.061 deg/s observed steps. The accel norm was 0.9732 nominal g.
Per-axis SD describes scatter within this run. The means differ across
runs and include unknown alignment, bias and filtering. Neither these
SDs nor the code steps bound accuracy.

* **devmotion6** exposed input ID 0, 108 bytes, no output or feature
  reports. No fused payload arrived. The driver event counts changed
  at about 50, 100 and 200/s for matching requests and about 200/s
  for 125 and 400 Hz requests. The last event occurred 9.98–10.00 s
  after restoring zero. At 400 Hz both CoreHID and IOHIDDevice matched
  the expected devices and received 2400 accelerometer reports each,
  but no devmotion6 reports. Element callbacks supplied neither stream.
  The cached accel element time advanced while the corresponding
  devmotion6 time remained zero. Direct input reads returned 0xe00002c7
  on both working raw devices and devmotion6. The registry listed motion
  restriction metadata and Allowed. These results separate driver activity
  from HID delivery. They cannot identify an entitlement, OS filter or
  vendor format as the cause. No mapped quaternion, fused gravity or
  independent Apple motion estimate is available.
* **LAS** delivered 26 nominal timestamped reports in 26 seconds.
  Polling separately returned 521 pairs, median separation 0.462 ms.
  At one rest position ID 1 stayed at 89° and ID 7 spanned 8881–8900.
  The nominal hundredth-degree interpretation remains a research input.
* **ALS** delivered 130 × 122 bytes at 5.009 Hz, median lag 0.647 ms.
  Five candidate LE32 fields at offsets 20–36 varied over 564–574,
  487–495, 752–763, 816–826 and 623–630. Their optical meanings remain
  unverified. **als-temp** produced five 14-byte reports at 0.999 Hz
  after a 1 s interval request for a thermal bias check. The four bytes
  starting at offset 2 stayed 00 40 1c 00. No temperature conversion
  or compensation follows from this run.
* **CMA** yielded 39 five-byte records with interarrival times from
  0.033 to 2563 ms in source time. Do not interpret those bursts as a
  uniform sample clock or a motion label. **wakehint** remained silent.
  Neither service was configured. There was no induced sleep, wake or
  change to the working ambient-light or lid configuration.

### Guided measurements and comparison

One user session captured the sweep and desk travel in separate runs.
There is no continuous trajectory across the priority pause. See the
local evidence at `~/Datasets/Train/Vision/20270101T061117Z-Mac-motion/`.
Open `index.html` beside its MP4s for synchronized Hallway playback.

**LAS 7 carries finer codes.** The guided sweep produced 790 sequential
ID 1/7 pairs at about 20 Hz. The 96 distinct codes (86.31°–116.52°)
matched all 21 observed integer values to within 0.5°. At the first
pause, 12 codes averaged 88.916° with 0.027° SD. The next pause gave
100.624° with 0.035° SD. At the end the mean was 90.032° with 0.034°
SD. Independent withheld lens fits changed by approximately 12.08°
between the first two pauses versus 11.71° on the fine code. Relative
to the initial pause the final changes were 1.10° and 1.12°.
The starting angle was not reproduced exactly.

The fit lost tags at the widest opening. The seventh-frame checks have
a 3.50 s gap, and the rendered pose withdraws for 3.08 s. Comparing
training fits with the angle signal, the best lag in a ±250 ms search
put LAS about 140 ms later, with a 0.63° clipped RMS residual. Residuals
after this shift had opposite median signs during opening and closing
(−0.67° and +1.57°). Camera filtering, varying support, hand motion and
base disturbances remain confounded. No lag correction was applied to
the scored replay. This supports the nominal scale and direction.
Independent subdegree accuracy, mechanical zero, absolute hysteresis
and repeatability at a fixed physical stop remain unresolved. Do not
replace the default encoder or calibrate an absolute zero from this.

**The fixed-lid interval did not verify a base rotation.** Independent
camera rotation differences during the base cue peaked at about 0.19°.
The strongest raw disturbance occurred during lid manipulation with
poor optical support. The separately supported base tilt, horizontal
axis signs, gyro alignment, sensor position and sensor-to-camera lever
remain unresolved. No inferred movement is used as truth.

**Vertical travel was observable.** With ID 1 fixed at 90°, held-out
median lens heights went from 247.97 to 354.82 to 246.53 mm in T0.
The rising and falling portions fitted +32.7 and −38.3 mm/s across
six withheld fits each. Specific-force magnitude impulses relative
to the pre-lift baseline were +37.9, −35.7, −33.1 and +37.4 mm/s
around the four transitions. The signs support the vertical force
hypothesis over short windows. These are conditional comparisons, with
timing, vibration and survey error. Do not infer absolute desk height
accuracy or identify constant velocity from an IMU alone.

### Held-out lens residuals

Median 3D distance in mm and rotation in degrees on common support.
These compare predictions with unused exposures from the same Desk
camera. The quiet run supplied the initial scale and effective alignment.
The guided scores are an exploratory second split after the first split
left no common desk support. Camera age and gaps determine coverage.

| Method | Quiet, 73/102 | Lid run, 126/137 | Base and desk run, 154/310 |
| --- | ---: | ---: | ---: |
| Latest available visual pose | 3.0 / 0.057 | 13.4 / 0.296 | 2.7 / 0.050 |
| Visual anchor plus current hinge | 3.0 / 0.070 | 13.4 / 0.257 | 2.7 / 0.068 |
| Open-loop IMU plus hinge | 355 / 0.068 | 8138 / 1.022 | 22531 / 1.468 |
| Gyro plus gravity, visual hinge position | 3.0 / 0.062 | 15.4 / 0.260 | 2.6 / 0.580 |
| Shadow visual-inertial | 2.8 / 0.069 | 16.3 / 0.268 | 2.6 / 0.067 |
| Shadow with ZUPT enabled | 2.8 / 0.069 | 16.3 / 0.268 | 2.6 / 0.067 |
| Apple fused | unavailable | unavailable | unavailable |

The lens errors have wide tails. In the lid recording the shadow 95th
percentile was 56.4 mm versus 27.2 mm with the camera alone. Velocity
from consecutive noisy hinge positions can amplify a jump during
extrapolation. At the edges of lost visual support the rendered lens
estimate reached −0.017 and +0.553 m in T0. Those excursions are
estimator failures. Keep this path shadow-only. The median desk results
do not demonstrate a positional improvement. Open-loop apparent travel
was already 0.80 m in 16.96 s at rest. Integrating the separate 72.96 s
recording diverged by hundreds of metres. The last two seconds still
had approximately (0.018, 0.029, −0.060) deg/s residual rate in the
provisional base axes after the earlier mean bias correction.

**ZUPT must remain guarded.** A separate replay through the actual
IMU-only detector used each recording's first two seconds as a fixed
gravity and rate reference. During 39.7–41.2 s of upward travel all
samples were classified quiet. The first held-out departure over 12 mm
occurred at 39.39 s, with the detector clearing at 42.01 s, about 2.62 s
later. It stayed nonquiet during the measured descent and reentered at
47.36 s. These are conditional events on this trace. They do not
establish a population false-positive rate or delay from physical onset.

On the separate quiet trace the IMU-only detector entered after 351 ms
and remained quiet for 97.7% of the post-initialization interval. The
full tracker asserted zero stationary updates on all three recordings,
including all 3321 supported quiet poses. The visual spread and freshness
conditions cannot certify rest here. Bias learning did not converge or
even begin. With and without ZUPT the outputs were byte-identical,
including a replay using all eligible visual inputs. Withholding 500 ms
of available visual updates in the desk recording caused 176 additional
withdrawals and the next supported estimate at 5.523 s, about 23 ms
past the imposed gap. This is an artificial dropout in real samples.

The Hallway fixture takes `OASIS_PHYSICAL_TAPE` and
`OASIS_PHYSICAL_BGR` under the `Articulated.PhysicalReplay` test.
It renders the existing Mac14,9 articulated asset from the three measured
replay paths. The first two panels use a common visual hinge position for
attitude comparison, with open-loop translation reported separately.
The third shows the shadow prediction, visual age and conditional
position spread. It preserves stale-pose withdrawal. There is no
change to the production camera display, GLB or Satellite calibration.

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

For raw captures, `laptop_replay --pairs RECORDING.csv` uses the online
one-to-one matcher before any conversion to SI. Preserve both source
times and the receipt of the completing report. Reject discontinuous
captures and motion service changes. Discard partial output on failure.
Per-stream queues retain up to 32 samples or 40 ms. The inter-sensor
limit remains 4 ms. Retain a short history of angles to select the last
observation at or before each sample even if polling overtook an IMU
batch. Unmatched samples never become repeated values.

Append `--poses` for both pose quaternions (XYZW), XY translations
alongside the existing Z columns, both full row-major 6×6 covariances,
bias estimates and the inertial quiet indication before visual checks.
Append `--no-zupt` instead for the same detailed output without applying
quiet corrections or learning biases. Unavailable poses have no such
fields. Compare on identical input and common support. Inertial quiet
alone cannot confirm zero base velocity.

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
