# Motor 01 commissioning · Station · 18 December 2026

**Control v19 runs without a pin sampler. No powered dispatch.** Station
uses measured signed A3/A4, paired feeder current and registered images.
The conductor owns the only motor writer. A fresh command remains necessary
for every renewal. The bridge and firmware watchdog paths are unchanged.
The installed controller has no `pins.sock`, sample generator or inferred
acknowledgment. The current physical gates are listed below.

## Live admission on 18 December

The control-only v18 replacement from `c522c62e` completed at 15:20:58 PST.
Control v19 applied the same runtime with the offline replay utility in
the source checkout and a separate control scheduling slice at 15:28:44.
All 411 entries matched the release manifest. The effective overlay and
running child matched v19. The retained bridge and telemetry run v12. Camera v13 recovered through
systemd. The [current commands](train-control.md) support passive manual
observation, single objectives and studies on motors 01–09. See the
[load tests and rollback](train-lab-validation.md) for limits.

Current check, lap, acceleration and study previews found no installed
qualified profiles or clearance. The partial check identified exactly
`max_amps`, `suspect_a`, `max_a2_s`, `exposure` and `seconds` as missing.
At rest, registration and passive native capture worked. These observations
cannot identify the fitted motor, qualify a powered step, certify an
independent stop or exclude a jam. No start, lap or park was attempted.

### Prior v15 admission

Control v15 ran `447c53f3` including the [source-time fixes](train-validation.md#source-time-scoring-on-v15)
in `e30cb188`. The detached control-only replacement completed at 14:40:29
PST. The release matched all 408 manifest entries. The 45.715 s transaction
included 17.658 s from stop to initialization. The retained Uno session,
camera v13, bridge v12 and telemetry v12 stayed in place.

Six partial check and six unconfigured study previews used the live
writer at idle. All passed the sensor, neutral, endpoint and stop checks.
Maximum owner ages were 120.14 ms at the ADC, 156.34 ms for paired current
and 897.09 ms for vision. A separate survey resolved all 291 exposures
at +65.64 to +66.01 mm and saw 987 neutral pad reports, 381 zero rail
readings, 200 idle reports and 199 healthy pairs at median 111.13 mA
Station and 56.29 mA far. A0 remained saturated. Some ADC messages reached
that separate subscriber as late as 340.53 ms. Its callback ages do not
measure owner deadlines. A 30 s direct follow-up took 601 owner samples,
all idle at zero with a connected endpoint. Maximum ADC, paired current
and image ages were 108.54, 92.02 and 217.73 ms respectively.

In the isolated DDS and pseudo-terminal test 79 active writes among 645
matched (64 at 57 and 15 at 59). Maximum decision to terminal was 55.750 ms.
The largest active renewal gap was 98.620 ms. The last active write
before forced owner loss preceded the replacement owner's first zero by
6.560 s. The simulated watchdog
expired. The recorder recovered, manual priority and missing feedback
stopped separate trials, and B persisted through owner replacement.
No measured hardware cutoff time follows from this test.

Raw logs are at `~/.local/state/oasis/motor01-scoring` on the Mac and
`~/.local/state/oasis/motor01-commission/scoring` on Station.

### First bounded check

Use the [partial check request](motor01-check.partial.json) with
`motor01 check --preview --profile PATH`. It cannot start the motor.
The [owner](../oasis_control/oasis_control/nodes/motor01.py#L429-L465)
checks request clearance separately from measured faults. A missing
profile or clearance is a request omission. The five null limits below
prevent constructing a run and comparing idle load with a qualified cap.
[Check](../oasis_control/oasis_control/train/commission.py)
needs no speed ladder, lap, rolling test, brake fit or parking result.

The Mac archive under `~/Datasets/Train/reports/phase-3/motor-01/characterization/health`
contains 19 forward ramp starts in `starts.csv`. First displacement
took 1.3426–2.5016 s and confirmation took 1.4759–2.6349 s from first
duty. L29 and L53 reached inferred 46 at first motion. At the first
46 plateau their complete tap scans had a median 1.9884 V each.
L65/L67 at 57 are rolling references. R42's 3.071 s was a separate
apex recovery. None of these was a direct step from zero on today's
consist. In particular the lower count cannot be assumed to climb.

| Field | Evidence, use and smallest remaining check |
|---|---|
| `mode`, `motor` | `check`, requested 01. Verify fitted motor and consist identity before clearance. The panel alone does not encode either. |
| `start`, `counts`, `roll` | One request at 46, no taper. All 19 historical 2.20 V targets map to this count. A protected shot must measure actual first motion and sustained travel. |
| `max_volts` | 2.214 V is the lowest configured ceiling allowing the bin-center request for 46. Confirm rail polarity, gain and cutoff with a reference on a bounded load. This software ceiling cannot limit pulse voltage or certify a safe supply. |
| `breakaway` | Candidate performance deadline 2.65 s, rounding the longest observed forward confirmation up to a 50 ms tick. Timing begins at response in the controller. Measure the direct step to two advances within independent protection. Shorten or omit the test if safe time is less. |
| `max_amps` | Unset. Verify each feeder's scale with a known load and the independent current trip and delay across both paths. Set a conservative channel ceiling covering the actual motor, driver and wiring. A supply label and quiet RMS are insufficient. |
| `suspect_a` | Unset. Measure normal start and loaded advance on the protected setup, with separate simultaneous RMS readings. Check the warning below the hard cap. Either channel at 160 mA missed 31 of 37 archived stationary windows. Treat a hidden jam as possible even below the warning. |
| `exposure` | Unset. Establish a tolerable stationary interval from a verified motor rating or a current-limited load and temperature test with initial condition and cooling known. It must cover the chosen breakaway deadline. |
| `max_a2_s` | Unset. Correlate the protected shot's two feeder RMS traces to a bounded motor load and heating limit. Integrate the larger squared RMS, reserve the stopping tail and debit prior attempts. Idle bias and split current preclude inferring winding heat from a lap. |
| `seconds` | Unset. Measure worst-case loss-of-demand to inactive rail on the protected load. Bound total time by thermal headroom, contained travel and the longest safe blind stall, including communication and stopping delay. The 0.50 s software reserve covers only the nominal scheduling, dispatch and watchdog terms. |

One instrumented protected load test can cover polarity, scales, loss
of drive and independent cutoff. Verify real manual priority and B with
motion prevented. Then use one contained, current-limited start within
the resulting hard bounds to measure motion and loading. No need to
cause an unprotected stall. Reuse measured calibration and limits for
unchanged equipment, orientation, cooling and load. Recheck current
pose, identity, route containment against **3 foot failure**, cutoff
state and remaining exposure before dispatch. Never reuse a clearance.
If no safe current-duration bound is established the check stays idle.

A subsequent [study](../oasis_control/oasis_control/train/commission.py)
needs measured speeds, loaded through drive, acceleration, drift, retry
budget, non-aliasing time bounds, peak margins, braking scatter, approach
and parking limits. The first ladder requires only 55 and 59. None of
those study inputs block the first check.

### Earlier v14 admission

The v14 build at `07f81137` passed all 12 sensor previews without a pin
sampler. It lacked clearance and profiles.
Two further **format-only** previews passed test fixtures via stdin,
with the same live sensors and no clearance. Both built the controller
and validated the adapter and idle load comparison. Only clearance
remained in those replies. The test values supplied no physical evidence.
Neither preview claimed ownership, issued a drive or wrote a run record.
The [CLI](../oasis_control/oasis_control/cli/motor01_cli.py) sends a
distinct preview operation. The owner returns before `begin_study`.
Acquisition still requires a continuous measured zero and optical
rest before any nonzero output. The preview is never a stored permit.

No new launch, circuit, PWM 59 pair, 64, 68, fastest repeat, descending
55 or parking measurement. The 38 crawl is still synthetic. Evidence
is under `~/.local/state/oasis/motor01-feedback` on the Mac and
`~/.local/state/oasis/motor01-commission/feedback` on Station. Earlier
records below describe their own builds.

**Decision.** The 223.946 ms gap included a late control iteration and a
simulated stop. The 21-minute v4 timing test delivered 25,186/25,186
frames, maximum decision to PTY 79.818 ms and maximum renewal interval
117.931 ms. Hardware timing is open. The rear stripe end now crosses
+40 mm right of print center. On held-out armed returns the scorer found
12/12 with no false crossings. Historical L67 at inferred 57 measures
41.847526 s there, versus the recorded landmark at 41.866166 s.
No physical speed, including 38 for parking, is qualified on this build.

See the [timing and crossing analysis](train-validation.md#decision-and-output-timing) for the measurements.

## What can be observed

| Link | Station evidence and limit |
|---|---|
|Request and calculation|Conductor publishes duty and D4 separately. Driver truncates 1023 × float32(0.020527 × abs(V)). Bin centers for 53/55/57/59/64/68 are 2.548/2.643/2.738/2.833/3.072/3.262 V.|
|Serial and MCU|Trace publication, callback, gate, queued write and bytes at PTY separately. A USB write does not prove parser receipt. The Uno has no applied-duty reply. The December isolated 14,298-byte readback matched the watchdog build. simavr's last rise was 249.8682 ms after frame start. Neither checks today's devices.|
|Applied output|At the [Uno](https://store.arduino.cc/products/arduino-uno-rev3), D4 low commands forward, D5 uses Timer0 OC0B. DTR can reset the board. The [18v15](https://www.pololu.com/product/755) brakes at PWM low. D8/D7 fault flags are insufficient for general overcurrent and thermal protection.|
|Rail|Signed A3/A4 divider difference, polarity reversed at Station, gain 0.9825 and roughly 73.53 ms time constant. Compare polarity, loaded gain and zero independently. A0 read full-scale 18.134 V, consistent with the reported divider fault. Check the supply with a meter. The old 12 V 5 A label is no current limit for Motor 01. A1 is an uncalibrated ACS712 tap.|
|Loading|PCA9548A channels 1/6 multiplex two [ACS37800s](https://www.allegromicro.com/en/products/sense/current-sensor-ics/integrated-current-sensors/acs37800). Use equal-stamp OK pairs, both channels and their own idle bands. These windowed samples cannot resolve peak winding current, joules, position or contact alone.|
|Motion|Only Station's registered 640×480 H.264 plus CameraInfo feeds the tracker. Confirm departure, returns and rest separately. A Logitech 046d:0a03 microphone is present on ALSA card 3. Tone corroborates load at most. Timing and gain are uncalibrated.|

Passive inventory found 119 samples on each feeder, last 113.31/50.48 mA,
status OK, no overcurrent, duty and differential zero, both fault counters
zero and E-stop false. These readings cannot establish physical isolation.
MegaPegasus (`oceanplatform`) had USB DualSense 054c:0ce6 and Kodi as
input publisher. Station saw 138 reports, initial maximum age 224.275 ms.
A loaded repeat reached 298.105 ms with 144 reports, beyond the 250 ms
manual timeout. These are independent subscriber ages. Keep the independent stop accessible.
A loaded subnet probe discovered both meter publishers but received no
pairs in its short window. A concurrent local subscriber still saw pairs.
A repeat obtained 122 readings on each channel, last 118.39/49.75 mA,
with fresh rail zero. The log includes transient sensor coherence errors
followed by recovery. Keep expiry and overcurrent checks in force.
The Station USB survey found no logic recorder or motor thermometer.
A CPU thermal sensor does not measure motor or driver temperature.

## Historical electrical comparison

Mac artifacts in `~/.local/state/oasis/motor01-commission/unattended/`
include `Motor-01.html`, `archive.json`, `Motor-01-L67.mp4`, `Ledger.md`
and `cost.csv`. The sheet switches timing references, traces simultaneous
currents and links the L67 time cursor to the film. Voltage and current
medians below cover each first +40 mm interval. Current pairs have the
same header timestamp, valid status and no overcurrent flag. The timing
radius sums the two empirical bracket allowances. It excludes absolute
camera alignment and clock systematics. Counts are inferred requests.

| Run | PWM | Target V | Rail V | Station mA | Far mA | Pairs | Seconds | Radius ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| L47 | 53 | 2.559 | 2.324 | 82.80 | 95.15 | 485 | 48.527977 | 22.09 |
| L48 | 55 | 2.627 | 2.418 | 84.98 | 96.60 | 447 | 44.738079 | 20.79 |
| L65 | 57 | 2.740 | 2.512 | 86.43 | 99.69 | 424 | 42.411432 | 20.49 |
| L67 | 57 | 2.740 | 2.512 | 86.07 | 99.14 | 419 | 41.847526 | 20.16 |
| L80 | 58 | 2.785 | 2.553 | 86.07 | 103.50 | 430 | 43.025173 | 19.18 |

The two 57 intervals differ by 0.563906 s. The single 58 did not beat
either 57. No evidence here qualifies a higher count, the fastest
repeat or a new 55 reference. The film uses nearest Station exposures
(maximum offset 33.33 ms) and verified 48 kHz mono PCM. Median alignment
of 2,392 microphone blocks left 5.383 ms maximum timestamp residual.
There is no acoustic latency calibration or view of the whole route.

## Qualification by operation

| Item | First use, existing evidence and substitute | Duration and blocker |
|---|---|---|
|Warm replacement|Retained tty and fresh feedback. The operating system and device stay up.|Already verified. No cold-reset experiment or feeder manipulation for a warm study.|
|Cold reset, wiring or USB loss|Separate possible DTR, reset and backfeed paths. Verify inactive behavior through the event or inhibit both feeds independently.|Only for those operations. Leave existing isolation intact.|
|Output verification|Commission forward polarity, response and loss of output against a bounded load with train motion prevented. An independent timed rail observation can bound output decay. Direct 5 V-compatible D4/D5 and UART capture is useful for pulse shape or exact watchdog latency.|One-time evidence after relevant changes. A filtered tap cannot measure the last digital pulse. No continuous waveform or MCU readback requirement for the controller.|
|Current|Confirm feeder identity, bias and scale with a known safe load and suitable reference. Check supply protection independently. Observe running and breakaway load during the bounded start.|No block on isolated work. Sound limits and valid paired readings for powered tests, both monitored continuously. Separate precision logger optional.|
|Temperature|Unknown motor and driver heating. Check initial and post-shot temperature and cooling with an appropriate surface probe or validated equivalent. Temperature at the case lags winding temperature.|No block on isolated work. Limit energy and observe during first shots. For sustained operation use a validated time/load envelope or direct monitoring and cutoff. No permanent logger implied.|
|Containment|Inspect consist, grade, clearances and falling hazards. Motor 06 had a reported 3 foot failure. Use a physical catch or equivalent contained route.|Before any motion and throughout. Motor 06 incidents supply no Motor 01 speed limit.|
|Stop|Verify the local manual B latch, timeout and independent accessible traction cutoff covering both feeds. Wireless delivery can fail and a delivered B stop persists across replacement.|Test B isolated. An effective independent stop is needed throughout powered work. A software stop alone is insufficient.|
|Off-camera observation|A jam can draw ordinary current. Unattended operation needs a bounded safe response even when no Station images show the train. An independent commissioning view can test hidden behavior.|During powered qualification and while blind hazards remain uncontrolled. Keep this evidence outside the product. No new camera needed.|
|Controller handoff|Exercise real neutral, deliberate claim, release, timeout and B with traction removed. USB presence, passive traffic and synthetic input cover only parts of the chain.|Once per relevant change before powered handoff. Keep manual priority available. An idle pad is no propulsion heartbeat.|
|Mac independence|Loopback-only detached execution, local CLI and owner replacement remove the remote client from the control path.|Software check completed. No physical Mac unplug or permanent Mac condition required.|

### First unresolved physical boundary

The first powered check lacks a verified safe load and exposure envelope
and route clearance. A bounded supply or known protected load can support
the first response measurement without requiring completed lap data.
The actual adapter label, pegged A0, quiet feeder medians and host
CPU temperature cannot bound winding heating in a jam. The observed
feeder ranges overlap in motion and at rest. Off-camera, a normal-looking
current does not rule out a stalled train. A jam must be safe through
the longest permitted blind interval or independently detected and cut
off. Verify the existing protection first. If it cannot interrupt both
paths on a stuck driver, the minimum added function is a fail-inactive
disconnect with verifiable state covering both feeds. Trace the split
and possible backfeeds before selecting a device. A time/load envelope
plus effective protection can avoid permanent temperature instrumentation.

## Short commissioning sequence

1. With independently verified isolation, preserve any operator stop.
   Check fresh zero and neutral. Verify configuration and direction through
   the sole owner on the isolated output or a protected dummy load.
   Once cleared for the isolated test, start neutral, use A with a light
   right trigger, release to neutral and verify zero. Check lost reports,
   deliberate takeover and B separately. Preserve any latched stop.
   Inhibit host renewal during an isolated active window and measure decay
   to continuous low independently. Verify no resumed output until fresh
   zero, neutral and new intentional demand. A commanded zero tests a
   different mechanism. Leave power off on any anomaly. Do not open a
   second serial port. A cold serial open can reset the Uno. No upload is needed.
2. Verify the actual supply, current protection and feeder scale. Use a
   bounded known load for rail sign, gain and settling. Check the camera
   fit and motor identity. Establish electrical, thermal, clearance and
   shutdown bounds for one shot before restoring traction.
   Do not require a measured lap, brake model or thermal curve to take that
   first observation.
3. Use **one** bounded launch within those limits, starting with the
   [partial request](#first-bounded-check) if the protected setup supports
   it. Measure command time, rail rise, paired RMS, time to two advances,
   grade response and thermal change. Stop if unresolved. Loaded stationary
   behavior warrants checking drag or effort. Normal voltage with sustained
   near-idle pairs warrants a contact investigation. A single dip, sound
   or still frame justifies neither a repeat nor a reseat.
4. If the same bounded exposure covers a return, use it. Otherwise extend
   once supported. `check` stops at the first moving return or earlier
   limit. Measure brake-to-rest from output, rail and post-stop images.
   Test a lower `roll` only after established movement. Compare 55 and
   53 first within measured limits, then bracket by small steps on the actual grade.
   Keep the lowest repeatable through drive and measured coast scatter.
   Do not assume 38 can move. A failed rolling step ends the check.
5. With qualified settings, stop band and temperature budget, `study`
   takes three matched +40 marks for two consecutive laps per count.
   Run 59, then 64, 68 and further admitted increments toward 20.000 s
   only with headroom. A shorter ladder can qualify 59 before adding 64.
   The controller excludes transitions and broken chains, bounds recovery
   and overdue progress, separates the best setting with a lower pair,
   repeats it independently, descends to 55 and verifies Station rest at
   zero. No separate approval per admitted step. Hold on exhausted limits,
   manual takeover, alarms or unverified parking. Review total exposure
   and cooling across dispatches. A new process cannot restore permission.

## Station release and rollback

The [stager](../oasis_control/scripts/stage-motor01.sh) builds only
`oasis_control` and `oasis_drivers_py` into a new prefix. Use a clean
Station management shell with a complete source copy, the four matching
camera files, the private PyAV install and a known compatible fallback.
The release fixes ROS prefix order and checks imports and calibration.
A relocated colcon setup previously added the same base via an extra
build path. Checksums cover the install, launchers, unit overrides, PyAV
and calibration. Check that the selected release matches the source.
Control runs v15 with v14 as its compatible idle fallback. The camera
runs v13 and the bridge and telemetry run v12. Reverting control to v14
restores the two scoring defects. Use the fallback only at idle.

```sh
base="$HOME/.local/state/oasis/motor01-commission"
run="$HOME/.local/state/oasis/motor01"
scripts="$HOME/Documents/oasis/oasis_tooling/scripts/station"
stage="$HOME/Documents/oasis/oasis_control/scripts/stage-motor01.sh"
release="$base/stage/v15"
fallback="$base/stage/v14"
# For a new deployment, set release to an unused path before building
~/.local/bin/oasis-agent-run --emoji 🚉 --label Station --detach station-build \
  "$stage" "$release" "$fallback/cal" "$fallback/av"
# After successful build and source verification
~/.local/bin/oasis-agent-run --emoji 🚉 --label Station --detach station-install \
  bash "$scripts/replace.sh" control "$release" "$fallback"
```

The [transaction](../oasis_tooling/scripts/station/replace.sh) takes the
same nonblocking Station lock as generic install and uninstall. It checks
both manifests and expected unit overrides, checks idle with fresh data,
installs definitions, loads the selected prefix and verifies the actual
executables, mappings, ROS graph and output. Roles are `control`,
`traction` (bridge and control), `camera`, `telemetry` and `all`. A bridge
change stops control first. The [retained tty](motor-pwm.md#station-software-replacement)
separates ordinary service replacement from hardware reset. PID 1 holds
a passive reference. Preserve the runtime target link. The active
Telemetrix process alone exchanges frames. Never clear the descriptor
store, reactivate a legacy opener, upload or power cycle as a fallback.

On failure the same checks apply to the fallback and the job reports
failure even if restored. If both fail, the transaction stops affected
control. Diagnose from the Screen log, journal, `$run/replacement.*`
and the actual selected prefix. For a deliberate rollback reverse
release and fallback arguments. An updated operator stop survives process
replacement. Startup never resumes a study. No physical profile is
installed. There is no dependency on the Mac after dispatch.

Use the following local client commands inside a marked Station shell.
The last two are alternatives for a qualified physical operation only.
`--clear` asserts present vehicle, route and exposure conditions. It cannot
supply missing feedback or clear an E-stop. Never copy bench inputs from
`stage` to the run directory. A local stop uses the control timer and is
unsuitable as the independent emergency cutoff.

```sh
"$release/motor01" status
"$release/motor01" check --preview
"$release/motor01" study --preview
"$release/motor01" stop
"$release/motor01" check --profile "$run/check.json" --clear
"$release/motor01" study --profile "$run/study.json" --clear
```

### Deployment observations

- At 03:04–03:12 PST the original bridge logged seven ping timeouts and
  reconnects during earlier load tests. Its PID stayed unchanged. The old
  code could reopen the port. Unobserved DTR resets and short pulses
  cannot be excluded. There was no commanded train movement.
- At 04:01 the transaction transferred the already open ttyACM0, inode
  2162, to systemd. The first activation and v5 fallback failed. The
  earlier initialization reset the running sampling clock. A retained-fd
  recovery drained 4,196 pending bytes and returned board identity,
  protocol 5.0.0 and increasing uptime. The new handshake omits RESET_DATA.
  The archived image on simavr had zero D5 rises across four initial
  parser states. Neither this replay nor filtered zero measures live D5.
- Early v7 checks failed on partial ADC batches during configuration.
  Require a complete A3/A4 scan and three seconds of fresh zero scans.
  Control then passed at 04:09. Full traction replacement passed at 04:11.
  The old template grouped camera and bridge under one CPU weight.
  Duplicate test workloads coincided with seven live v8 ping failures.
  The retained connection recovered each time. The final reader drains
  bounded batches, yields without an artificial packet timer and handles
  uptime asynchronously. The bridge now competes directly in system.slice.
- The first four-unit check rejected the power-meter library because
  procfs resolved the base install symlink. Both names were the same inode.
  Compare canonical paths and independently verify prefix order. At
  04:25:11 all four v11 roles passed, including the actual camera and
  meter libraries. At 04:25:59 a deliberately failed control start led to
  automatic restoration of v11, verified idle at 04:26:25. No script
  changed firmware, cold boot policy, wiring or traction supply.
- The private paired test used the installed bridge and conductor,
  loopback-only network and IPC, a terminal standing in for the Uno,
  re-stamped H.264 and synthetic electrical and pad inputs. Local stop,
  deliberate takeover, lost pin data, forced owner loss, inactive startup,
  B latch through replacement and refused dispatch passed. The 7.955 s
  forced-loss gap in `both9` includes process replacement. The fixture
  expired. Physical B delivery, pin cutoff and movement remain untested.

### Earlier v12 deployment

At 04:41:52 PST v12 replaced all four units. The released code matches
OASIS `36f607e5` on both the Mac and Station. A local bundle fast-forwarded
the Station checkout from `87c5e03b` without changing its edited MCU
submodules. The sorted source checksum digests start with `b1ef0f2c49d0`
for control, `ac9cacdd2997` for drivers and `efb264a441f7` for maintenance.
Both installed Python module trees matched. The transaction checked all
405 manifest entries, both loaded C++ libraries, control and bridge
executables, Fast DDS, prefix order, one D4/D5 publisher and subscriber
and fresh data. No retired study service was found.

Each required Station container or conductor exit now shuts down its
launcher so systemd replaces the unit. Auxiliary monitor and WoL nodes
respawn separately. The bridge is its own main process. At 04:42:05 a
deliberate SIGTERM to the idle conductor triggered automatic replacement.
The next initialization completed after 20.279 s. The latch remained
false, duty and rail zero. Camera observations resumed after decoder
warmup. The retained Uno uptime increased from 2,995,218 ms at the
first handover to 5,362,481 ms at the last bridge start.

Mac checks passed formatting, imports, lint, typing, 386 control tests
and 196 driver tests. Four Linux tests including alias exclusion and
the retained protocol passed. The v12 loopback trial matched 16 writes
at 57 and 16 at 59. Maximum decision to PTY was 53.184 ms. The forced
kill left 6.846 s until the next zero. The synthetic board expired.
A separate B test preserved a true latch through replacement and refused
dispatch. There was no forced live input or live watchdog test.

### Earlier v12 physical observation

A passive 20 s Station observation after recovery matched calibration on
295 camera info reports. All 294 registered exposures resolved a stationary
rear at +65.64 to +66.38 mm, median +66.01 mm. The largest exposure gap
was 66.899 ms. The camera identifies the visible boxcar, without verifying
which motor is fitted. The 1,194 input reports contained no button or
trigger demand. All 219 D5 requests, 356 rail reports and 177 conductor
duties were zero. The 164 equal-stamp feeder pairs had medians 117.48
and 51.93 mA with maximum source gap 112.43 ms. A0 was full scale.
The 198 ADC reports and these windowed readings cannot rule out brief
transients. This is a starting pose observation, with no parking attempt.

The second passive capture, after restarting the stalled encoder,
resolved 285 exposures. All 240 D5 requests and 376 rail reports were
zero. The 196 matched feeder pairs had medians 118.75 and 52.66 mA.
The 12 s excerpt in `Station-rest.mp4` contains 120 matched pairs,
179 exposure timestamps within the interval and 180 output frames.
Maximum nearest exposure offset was 42.91 ms. The audio index residual
was at most 1.742 ms across 949 blocks. This measures timestamp fit
only. The first failed recording with no frames remains separate.

### Camera recovery

Only the camera changed to v13 (`0d4902f1`) at 04:58:40 PST. The
release includes a [keyframe check](../oasis_drivers_py/oasis_drivers/launch/camera_watchdog.py).
Checksums cover 407 entries. The original encoder stall in the
[timing record](train-validation.md#live-camera-interruption) needed
a camera restart. To test the fix, suspend only the camera container
with the conductor idle. At 04:58:59.953 the induced freeze stopped
frames. At 04:59:45.022 systemd timed out the unit. At 05:00:06.254
the conductor reported a 150 ms old observation. Total recovery took
66.301 s. Control, bridge and telemetry kept the same processes and
restart counts. Duty remained zero. This reproduces the missing stream,
without forcing a kernel fault. It does not prove recovery from an
uninterruptible driver hang. Mac retest passed 386 control and 197
driver tests. Linux abstract socket coverage is separate.

The recovered camera ran through two minutes with two concurrent C++
compiler loops and synchronous status recording. The two loops completed
ten compilations including drain. All 1,176 status samples were idle
with a valid endpoint and zero rail and duty. No timeouts or alarms.
Maximum sensor ages were 1.389 s for processed images, 229.63 ms for
the feeder pair and 184.71 ms for ADC. The camera watchdog follows
source keyframes, so processing latency is measured separately. A
subsequent full health check saw 58 H.264 and 31 ADC messages and 31
readings from each feeder. Both motor topics had the single expected
writer and reader. The retained descriptor still referred to inode
2162. The final camera source digests start `2c6a098dbf72` (control),
`6cfc829880cd` (drivers) and `7cfe2eeb5652` (maintenance). Both active
release manifests passed.

The Mac report is in `~/Datasets/Train/reports/motor-01-20261218/`.
Open `Motor-01.html` next to the two videos. `Ledger.md` and `cost.csv`
separate engineering, installations, recovery, passive observations
and private tests. The capture data and both verification logs remain
available alongside the report or in the retained host directories.

## Measurement inputs

- [Configuration](../oasis_control/oasis_control/train/commission.py) uses
  JSON `motor` equal to `"01"`, `mode` equal to `"check"` or `"study"`,
  `seconds`, `max_a2_s`, `max_amps`, `suspect_a`, `max_volts`, `start`,
  `breakaway` and `exposure` in seconds, and `counts`. Check admits just
  the launch plus optional lower `roll`. Accumulate the larger feeder RMS
  squared over time, using the cap for missing data. Reserve 0.50 s for a
  tick, two dispatch windows and watchdog. Bound additional USB and
  shutdown delay physically. This proxy cannot certify winding temperature.
- Study adds `loaded`, `speeds` in mm/s by count, `acceleration` in seconds,
  fractional `drift`, `retry_budget` in normalized duty² seconds, `ladder`
  rows [count, fastest s, slowest s, peak A] starting 55,59, and `parking`
  with `approach`, `crawl`, `brake` and `coast_spread` in seconds,
  `return_drive` permission, `goal` and `tolerance` in mm, `verify` and
  `approach_budget` in seconds. Use measured settings and current limits.
- Optional diagnostics only. `OASIS_PIN_DIAGNOSTICS=1` enables
  `pins.sock` on startup for a connected test instrument. A datagram
  consists of eight little-endian monotonic capture-end nanoseconds
  and 32,000 samples at 4 MS/s, D4 bit zero and D5 bit one. An 8 ms
  window can miss pulses outside its span. The [feedback contract](train-validation.md#production-feedback)
  distinguishes missing, mixed and contradictory evidence. No physical
  sampler is installed. Never use an echo of the command as readback.
- Station retains `run-*.jsonl` with settings, plane, decisions, observations,
  exclusions, crossings and stop evidence. Reject incomplete traces.
  The Mac and Station retain `~/.local/state/oasis/motor01-commission`.
  See `geometry.py`, `compare.py`, `steady.py` and `geometry/` on the Mac,
  `sustained/`, `group/loaded/`, `flat/sustained/`, `guard/sustained/` and `stage/` on Station. Earlier results
  remain in `train-progress` and the original Train dataset.
