# Station commissioning for motors 01 through 09

Use [the operating commands](train-control.md) and [validation results](train-lab-validation.md).
Station uses the signed same-scan A3/A4 difference, both
feeders, the Station camera and optional synchronized native microphone.
A missing setting, missing calibration and a measured fault are distinct.

## Live admission on 18 December

**Motor 01 with yellow boxcar, owner identification.** During the v25
`observe` recording, manual demand reached 2.069 V (inferred request
43, applied count unknown). At 18:06:04.715 PST the filtered A4−A3
reading peaked at +1.599 V. The nearest paired scan at .721 read
132.2 mA Station and 101.7 mA far. The first subsequent scan within
the zero band was at .916. The native microphone's median PWM-band
level rose from −95.2 to −45.7 dBFS. The registered rear spanned
+66.75 to +67.49 mm across 3,000 exposures. No resolved movement or
+40 mm crossing. These observations cannot distinguish lost contact,
insufficient drive or a loaded stall. No automatic launch or park.

The owner reported both LEGO feeders disconnected, an unsoldered A0
resistor and a protected route. Connection state during individual pulses
is unknown. The last neutral B input and latch publications were at
18:06:18.112 and .151 PST, after return to zero. The 39.445 ms difference
includes clock uncertainty. It measures neither reaction time nor loaded
stopping time. B remained latched through replacement. No independent
common power-off control within reach was identified. See [failure modes](station-traction.md#failure-modes-and-existing-coverage).

Station retains `observed-1797645916203326679.json` separately in the
equipment directory and `01/`. These record observations only. Account
for the two manual bursts in the trace and two earlier journal bursts
when establishing the next initial thermal condition. Actual winding
exposure is unknown. No limits, debit or permission were inferred.

The owner subsequently reported a supply repair and replacement of both
10 µF rail capacitors with 1 µF. The [post-repair A0 readings](station-traction.md#supply-investigation)
were unsaturated. Historical drive evidence predates the change in
filtering. Recheck loaded response and noise before transferring limits.
The subsequent Station journal shows manual B changes and nonzero
requests between 19:40:34 and 19:41:13 PST. See `train-rc/manual.log`.
These are requests only. Applied drive, exposure and travel during
those inputs remain unknown. After idle checks the stop was restored.

### Earlier passive surveys

The rear was visible at +66.75 mm at
17:08:45.358 PST (v22). The v23 recording starts on a clear grid at
17:14:34.825. The independent v24 survey also shows empty rails.
During the v24 combined workload, 3,416 clear observations were followed
by 330 with a rear from 17:30:31.974, including +66.75 and +67.12 mm.
The separate film shows a yellow car. Recorded differential and demand
were zero. Coverage is discontinuous. These observations cannot explain
the change, establish motor identity or count as a return or park.

The [owner's wiring record and five original photos](station-traction.md)
establish manual disconnects at the common barrel and removable LEGO
connections. The older survey at
`~/Datasets/Train/reports/restart-safety/connected/report.md` did not
establish an independent automatic trip. It predates descriptor retention.
The host CPU sensor cannot measure motor temperature. Check the upper red
clip and A0 circuit under isolation before energizing.

The v25 owner found a connected endpoint, no latched stop or reported
fault, zero duty and signed rail, and rear near +67 mm. All nine installed
records were ineligible for power. For 01 the unbound partial check lists no
`max_amps`, `max_a2_s`, `exposure` or `seconds`. Binding measured limits
can supply defaults. There is no qualified equipment and motor envelope,
new launch, circuit or verified park.

The earlier equipment record retains 174 passive feeder pairs with medians
112.94 and 55.20 mA. All 157 A0 observations were full scale. All
313 differential readings were zero and 1137 pad reports neutral.
See `lab20/rest.jsonl` and `lab22/ready*.json` in the [release record](train-lab-validation.md).

The v25 independent film capture had 193 registered rear observations
at +66.75 to +67.12 mm, 398 differential zeros, 201 zero duty reports,
188 valid feeder pairs (median 118.39 and 51.93 mA RMS) and 953 neutral
pad reports. A separate live subscriber saw 72 clipped A0 values,
30 invalid supply publications and 30 conductor reports with invalid
supply and spread, zero duty, zero differential and zero fault counts.
See `lab25/film/rest.jsonl`, `adc.json` and `ready*.json`. No present
electrical zero establishes isolation. No actual readmission was proven.

## Three levels of qualification

1. **Station, shared by 01–09.** Bind the unchanged equipment, supply
   measurement, signed voltage and both feeder scales, applicable stop,
   loss through output decay, takeover and physical containment to the
   [installation tests](station-traction.md). Renew the affected evidence
   after changes. Reuse references for the rest. Relative registration
   first matters for a lap, park, pair or study. A timed drive sharing a
   file with circuit data no longer inherits that prerequisite.
2. **Motor and consist.** Identify the actual motor and direction, verify
   fit, initial temperature, applicable current, voltage, stationary time,
   cumulative time and load limits. Bound the very first shot independently
   by rating or protected current, energy, time and temperature evidence.
   Start with one contained `check`. Capture the actual load, direction,
   displacement and stop. No prior lap, measured crawl, warning threshold,
   measured cooling interval or full speed model is needed to take it.
3. **Operation.** Choose only the [fields used by this maneuver](train-control.md#profiles-and-extensions).
   A timed shot can charge all time as stationary. A displacement needs
   visible stopping room. A parked circuit adds calibrated +70 mm return,
   non-aliasing time bounds, measured approach, stable through drive,
   coast scatter and a goal that admits another departure. A pair adds
   the loaded 59 row, margin, any qualified retry and three settled +40 mm
   crossings. Budget the parking approach separately. A study adds the
   tested ladder, repeat and descent. No higher setting gates the pair.

For each operation the [conductor](../oasis_control/oasis_control/nodes/motor01.py)
checks a fresh request and present clearance, exclusive operation and
recorder, neutral input and stop state, connected writer, paired currents
within bounds, alarms, measured rail zero, idle demand, no contradictory
pin evidence and recent visible rear. It checks the pose against the
selected plan, validates the command bins and persists the debit before
ownership. Recheck freshness after disk I/O. Fresh zero and actual dispatch
precede powered state. A missing pin sampler leaves applied count unknown.
Station can repeat these checks. It cannot certify which motor was fitted,
mechanical containment, temperature or a working cutoff from these data.

## Evidence and reservations

Use `motor01 ready --motor NN`. It reads the following JSON records in
`~/.local/state/oasis/motor01` and runs ordinary previews. Each qualified
record carries an `evidence` reference and `valid_until` in Unix seconds
covering the whole proposed attempt. Change equipment identity after
relevant wiring or calibration changes. References should locate the
actual measurement and its uncertainty. A label and future expiry
cannot verify a physical claim.

| File | Scope and units |
|---|---|
| `equipment.json` | Stable `equipment` ID. References for `supply`, `rail`, `feeders`, `cutoff`, `takeover`, `containment` and, for circuits and studies, `relative_position`. Measured worst end-to-inactive `loss_seconds`, `max_amps` per channel and `max_volts` on the signed monitor. |
| `NN/limits.json` | Matching `equipment`, `motor` string and `conditions` ID for direction, consist, geometry, cooling and initial temperature. Motor caps in the same units. Hard cumulative `seconds`, `exposure` in suspect seconds, `max_a2_s` feeder proxy and, when known, measured full `cooling` seconds. Cover worst credible hidden stationary load or independently interrupt it. |
| `NN/check.json` | Same `motor` and `conditions`, `mode` check, `start`, `counts`, whole operation `seconds` and any tighter limits. Optional lower `roll`. An explicit duration argument ends positive demand earlier. Include acquisition and recording time in the file budget. |
| `NN/motion.json`, `NN/study.json` | Same binding and operation limits with measured [maneuver parameters](train-control.md#profiles-and-extensions). Retain successful source clips, failures and applicable bounds when advancing. An explicit profile can select a particular experiment within the installed hard limits. |
| `NN/exposure.json` | Single owner, atomic pre-charge. Preserve through deployment, relaunch and profile edits. Keep this record with the motor. |

Use the tighter equipment and motor caps. Reserve the greater of measured
loss time and 0.50 s for software delays. A protected `check`, `drive`, `move` or `accelerate` without
`suspect_a` must cover the whole duration as potentially stationary.
`breakaway` can use that exposure ceiling. Hardware conditions must already
make that interval tolerable. A check can establish the warning from
simultaneous motion and load observations. A low reading cannot exclude
a stall. Reuse measurements only within their tested scope.

At admission, before ownership, the conductor reserves the full requested
time, feeder proxy and stationary allocation. When absent the operation
proxy is current cap squared times duration. From first dispatch integrate
the larger simultaneous feeder RMS squared, with the cap for missing
feedback. Reserve the shutdown tail. This statistic is in A²s. Split
feeds, idle offsets, PWM recirculation and filtering prevent direct
conversion to winding RMS, electrical energy or winding temperature.
Recovery duty² seconds are a separate effort bound.

The reservation is a conservative debit, distinct from measured exposure.
Only the same owner can restore the exact prior record on pre-ownership
expiry or normal termination with no positive dispatch. It first matches
the debit on disk. Ambiguous delivery, takeover and owner loss retain it.
Unknown cooling gives no automatic
replenishment. Full cooling is timed from the
latest reserved end on the same monotonic boot, or from boot after a
host restart. A shorter later reservation cannot shorten the previous
cooling requirement. Size cumulative limits for all planned attempts.
Account for any manual use or changed initial temperature in fresh
clearance. Keep independent protection effective throughout. No archived
result, preview or software reload grants clearance.

### Admission by evidence scope

| Scope | What belongs here |
|---|---|
| Shared installation | Uno identity, paired tap conversion and filter response, meter identities, camera registration, microphone format and gain, command expiry, watchdog and fresh-zero behavior. Keep the four Train electrical studies by reference. Their interrupted-renewal trial brackets inactive output at 248–285 ms after the last write on open outputs. |
| Required before a powered probe | Verified current and stationary exposure envelope at the starting temperature, protected voltage and feeder bounds, measured loss through decay, independent common interruption, containment through worst coast, correct consist and fresh clearance. Bind equipment, motor, conditions, evidence and expiry. Check live feedback, writer, neutral, stop and exposure records. |
| Measure on this motor | Direct breakaway, startup load, warning distribution, sound, velocity, rolling threshold, coast, cooling and direction dependence. Unknown cooling gives no credit. Keep independent records under each motor ID. |
| Later restrictions | Visible displacement needs position and braking bounds. A circuit adds survey, non-aliasing times and a repeatable approach. A pair adds the 59 row and enough time and load for launch, three returns and a parking approach. A ladder, repeats and descent belong to the extended study. |
| Unnecessary for a first check | Previous movement, learned warning, prior lap, parking model, measured cooling period and global survey. The feeder proxy reservation can be computed from a verified per-channel cap squared times the entire authorized duration. The cumulative ceiling still needs independent justification. |

Recheck only affected properties after a change. A bounded reference load
can establish both feeder scales and the loaded voltage response while
timing independent power removal at **both** ends. Measure command loss
separately. Verify no automatic restart. For stationary safety use the
actual motor rating or independently bounded current, duration and thermal
evidence including starting conditions. Do not derive that limit from RMS
offsets, prior travel, software maxima or an unloaded hold.

### First bounded check

`ready SECONDS --motor NN --supervised` previews only that attended
duration against installed records. A preview cannot reserve exposure.
For an explicit profile, `check SECONDS --supervised --preview` evaluates a timed check for an
attending person with a tested independent common stop. Only this check
can substitute `manual_cutoff` evidence and `manual_loss_seconds` for
the automatic `cutoff` and verified `takeover` references. Include
intervention and decay in that time. Reserve the longest of this bound,
`loss_seconds` and the software reserve. Keep all other checks, including
fresh clearance, no latch, measured limits, stopping room and a neutral
pad. The flag records no continuing attendance. A protected check
can establish motion and current response before qualifying moving
handoff. Include the whole timed pulse, a decision period and the loss
reserve in stationary exposure, even with a learned warning. The entire
possible travel must fit before launch. The timed check stops on loss of
panel correspondence or a pose older than the 0.5 s tracking window.
With `--audio`, require half a second of fresh pre-trigger levels.
This consumes acquisition time within the original reservation. A lap or pair cannot use this exception.

The [partial request](motor01-check.partial.json) documents the Motor 01
candidate. `motor01 check --preview --profile PATH` never acquires the
writer. See the [owner](../oasis_control/oasis_control/nodes/motor01.py)
and [parser](../oasis_control/oasis_control/train/commission.py).
For 02–09 use a separate directory and a candidate justified for that
motor under the protected setup. Never copy Motor 01 limits.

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
| `mode`, `motor` | `check`, owner confirms 01 and yellow boxcar. Bind to that consist and recheck if changed. The panel alone does not encode either. |
| `start`, `counts`, `roll` | One request at 46, no taper. All 19 historical 2.20 V targets map to this count. A protected shot must measure actual first motion and sustained travel. |
| `max_volts` | 2.214 V is the lowest configured ceiling allowing the bin-center request for 46. Confirm rail polarity, gain and cutoff with a reference on a bounded load. This software ceiling cannot limit pulse voltage or certify a safe supply. |
| `breakaway` | Candidate performance deadline 2.65 s, rounding the longest observed forward confirmation up to a 50 ms tick. Timing begins at response in the controller. Measure the direct step to two advances within independent protection. Shorten or omit the test if safe time is less. |
| `max_amps` | Unset. Verify each feeder's scale with a known load and the independent current trip and delay across both paths. Set a conservative channel ceiling covering the actual motor, driver and wiring. A supply label and quiet RMS are insufficient. |
| `suspect_a` | Optional on a fully bounded first check. Measure normal start and loaded advance on the protected setup, with separate simultaneous RMS readings. Check the warning below the hard cap. Either channel at 160 mA missed 31 of 37 archived stationary windows. Treat a hidden jam as possible even below the warning. |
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
and parking limits. A pair needs just the 59 row. None of
those study inputs block the first check.

### Transfer of historical measurements

In the same `health` directory, `coasting.csv` contains ten approaches
at 64.65–120.83 mm/s. Median request-to-zero was 31.2 ms. Median
post-zero travel was 5.52 mm, range 2.31–8.24 mm. These observations
guide initial clearance, with scatter and direction retained. They
cannot establish a loaded crawl. Earlier S-curve and grade passages
support keeping drive through demanding segments. R46 stalled after
early taper. R47 held inferred 61 through its climb. Different direction
and load prevent assigning those limits to a direct forward start.

L102 showed low load near 114/54 mA. R105 and R106 were stationary under
load with respective peak magnitudes 2.002 and 2.714 V. R110 reached
−2.630 V with no resolved progress. Only about 122 ms at inferred 61
preceded zero. Do not repeat a failed load without a supported changed
maneuver. Use signed voltage, *both* currents, registered movement and
audio together. Confirm pickup electrically before diagnosing a loss.
See `R105-powered.csv`, `r106-powered.csv`, `R110-uphill.md`,
`Motor-01-Station-only.md` and the [archive comparisons](train-validation.md#what-the-archives-establish).

Five forward archive stops (L37/43/46/47/48) at 99.23–120.83 mm/s
had 22.3–43.0 ms from decision to recorded zero and 2.31–5.87 mm
estimated coast. Coast divided by approach speed ranged from 19.1 to
54.6 ms. Using constant speed until zero gives 5.47–10.49 mm total
after the decision. The 66.6–66.7 ms image spacing and 0.74–8.94 mm
coast bounds limit that inference. These estimates omit the current
observation delay and do not bound the 59-to-approach transition.
L80 recorded 121.9 ms to electrical half response on 58 to 55.
Measure the full travel to stable rolling separately. Use the
[approach bounds](train-control.md#circuit-and-park) only after repeated
loaded entries. Verify the fixed target and next departure independently.

## What can be observed

| Link | Station evidence and limit |
|---|---|
|Request and calculation|Conductor publishes duty and D4 separately. Driver truncates 1023 × float32(0.020527 × abs(V)). Bin centers for 53/55/57/59/64/68 are 2.548/2.643/2.738/2.833/3.072/3.262 V.|
|Serial and MCU|Trace publication, callback, gate, queued write and bytes at PTY separately. A USB write does not prove parser receipt. The paired scan now includes an output and timer snapshot. Check OC0B and PORTD5 before interpreting OCR0B. There is no per-write acknowledgement. The December isolated 14,298-byte readback matched the watchdog build. simavr's last rise was 249.8682 ms after frame start. Neither checks today's devices.|
|Applied output|At the [Uno](https://store.arduino.cc/products/arduino-uno-rev3), D4 low commands forward, D5 uses Timer0 OC0B. DTR can reset the board. The [18v15](https://www.pololu.com/product/755) brakes at PWM low. D8/D7 fault flags are insufficient for general overcurrent and thermal protection.|
|Rail|Signed A3/A4 divider difference, polarity reversed at Station, gain 0.9825 and nominal 7.41/7.43 ms time constants after the capacitor swap. Compare polarity, loaded gain and zero independently. A0 saturation invalidates the supply estimate. See the [divider diagnosis](station-traction.md#supply-investigation). A1 is an uncalibrated ACS712 tap.|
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
|Cold reset, wiring or USB loss|Separate possible DTR, reset and backfeed paths. Verify inactive behavior through the event or verify common inhibition covering both feeds.|Only for those operations. Leave existing isolation intact.|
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
and independent interruption. A bounded supply or known protected load can support
the first response measurement without requiring completed lap data.
The adapter label, idle A0 readings, quiet feeder medians and host
CPU temperature cannot bound winding heating in a jam. The observed
feeder ranges overlap in motion and at rest. Off-camera, a normal-looking
current does not rule out a stalled train. A jam must be safe through
the longest permitted blind interval or independently detected and cut
off. The owner's acceptance of **3 foot failure** does not bound heating
or establish electrical limits. Verify the repaired
[divider](station-traction.md#supply-investigation) against an independent
meter for loaded supply measurements.
The [existing stop paths](station-traction.md#minimum-common-protection)
have no verified independent interruption bound for this installation.

## Short commissioning sequence

Consolidate hands-on work in one visit. Use a suitable meter, a known
bounded load, a current/time-limited source or verified equivalent and a
temperature reference. Add temporary isolated timing capture only where
needed to resolve the decay bound. Do not switch clips or plugs under load.

1. Follow the [isolation and inspection sequence](station-traction.md#maintenance-boundaries).
   Check the exposed strands, A0 return, motor ID, containment and route.
   With independently verified isolation, preserve any operator stop.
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
5. Verify one `lap`, parked rest and fresh eligibility. Use measured
   scatter and remaining exposure to decide whether to admit `pair --audio`. A normal
   launch with `--audio` can provide all four acceleration brackets.
   Keep the +40 mm reference fixed for flying intervals. Confirm parked
   rest and fresh readiness separately. For a later speed search, `study`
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
Control uses v26 and telemetry v22, with idle fallbacks v25 and v12
respectively. The independent camera runs v13 and bridge v12. Keep
fallback operation idle. Control v19 predates persistent exposure.

```sh
base="$HOME/.local/state/oasis/motor01-commission"
run="$HOME/.local/state/oasis/motor01"
scripts="$base/lab26/src/oasis_tooling/scripts/station"
stage="$base/lab26/src/oasis_control/scripts/stage-motor01.sh"
release="$base/stage/v26"
fallback="$base/stage/v25"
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
a passive reference. Preserve the [boot configuration](motor-pwm.md#station-boot)
and multi-user target link. The active
Telemetrix process alone exchanges frames. Never clear the descriptor
store, reactivate a legacy opener, upload or power cycle as a fallback.

On failure the same checks apply to the fallback and the job reports
failure even if restored. If both fail, the transaction stops affected
control. Diagnose from the Screen log, journal, `$run/replacement.*`
and the actual selected prefix. For a deliberate rollback reverse
release and fallback arguments. An updated operator stop survives process
replacement. Startup never resumes a study. No qualified drive profile is installed.
The Mac can disconnect after dispatch.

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
"$release/motor01" lap --audio --clear
"$release/motor01" pair --audio --clear
```

### Deployment observations

The [validation history](train-validation.md#decision-and-output-timing)
retains timing and early pairing measurements. Historical builds and
session identifiers describe what ran. Use the [release comparison](train-lab-validation.md)
and active manifests for current identity.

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

The earlier Mac report is in `~/Datasets/Train/reports/motor-01-20261218/`.
The v23–25 evidence is in `~/.local/state/oasis/train-feeders/report/`.
The v22 report is in `~/.local/state/oasis/train-lifecycle/report/`.
Open `Motor-01.html` next to the two videos. `Ledger.md` and `cost.csv`
separate engineering, installations, recovery, passive observations
and private tests. The capture data and both verification logs remain
available alongside the report or in the retained host directories.

## Measurement inputs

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
