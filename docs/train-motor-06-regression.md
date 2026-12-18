# Motor 06 · Phase 2A replay

**The watch detected electrical load loss in all six reference windows and
identified both runs with rejected trigger input.** The S-curve derailment
produced a brief feeder change with the motor still drawing current. The
**3 foot failure** produced two feeder changes followed by low load.
Neither event establishes a reliable trigger for stopping the train.

## Evidence and timing

The 12 original sessions recorded on December 12, 2026 Pacific contain
319,594 observations across 1,303.998 s (21 min 44 s). Each export,
manifest, bag database and bag metadata file matched its saved SHA-256.
The Phase 1 bag checks matched the native samples and their receipts.
Replay read the exported records in local receipt order without ROS. It
formed 12,898 exact-time meter pairs. The result was 34 openings, 34
closes and nine merged clips with 111,130 rows. All nine clips passed
decompression, row count and time-order checks. All post-windows completed.
The start of a recording limits the available pre-event history.

This is a retrospective comparison on one motor. The low-load references
come from Phase 1 electrical screening, with operator accounts providing
context. They share inputs with the new detector. Only two runs have
reported physical derailments. Neither has synchronized wheel observations.
Alert totals count rule activations. One physical episode can trigger many.

| Run | Session suffix | Samples | What happened and what the observer reported |
| --- | --- | ---: | --- |
| 01 | 2d92cee1 | 12,832 | General drive. One high-current warning during a reverse acceleration. No confirmed overload. |
| 02 | b1966d69 | 17,274 | Car stayed on rails and recovered on its own. One contact warning followed by three high-current warnings after load returned. |
| 03 | 4df11548 | 22,366 | Six starting attempts. No alerts. The one unsuccessful start has no individual time label. |
| 04 | 1844fd65 | 10,072 | Five marked starts. No alerts during the ramps or reverse markers. |
| 05 | ca867b96 | 31,987 | Positioning setup and waiting. No alerts. |
| 06 | 6165181f | 13,280 | Positioning in both directions. Two contact warnings, including one while the board was mostly obscured. Other reported hesitations lack timestamps. |
| 07 | d523bb0f | 54,803 | Standing launches. No alerts during setup or the five powered launches. |
| 08 | 7d8550ba | 13,661 | Zero output. Sixteen input deadline crossings, one overlapping IMU gap and one rejected-command episode. No electrical loss alert. |
| 09 | 0e95e614 | 32,772 | Two slow laps. A redistribution review and contact warning on the first near the far feeder. No alerts on lap two despite occasional jerkiness. |
| 10 | 30fd8f7e | 38,984 | Releases. One input gap, one rejected-command episode, then a separate electrical cutout. |
| 11 | b8a6b7fd | 58,437 | S-curve derailment. One redistribution review. The motor remained on the rails. |
| 12 | 0d3a7da3 | 13,126 | 3 foot failure. Two redistribution reviews, then a contact warning. |

## How long the contact warning took

All times below are seconds from the respective session start. The first
idle pair is the retrospective reference. Onset is the first qualifying
driven pair in the detector's retained window. Detection is the receipt
time of the pair completing the test. These latencies include sampling,
persistence, transport and clock differences. They exclude unobserved
time before the first measured change.

| Run | First idle pair | Onset | Detected | From first idle | From onset | Why the episode closed |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| 02 | 12.306 | 13.406 | 13.726 | 1,420 ms | 320 ms | Load returned at 15.727 s |
| 06 | 29.307 | 29.307 | 29.527 | 220 ms | 220 ms | Load returned at 30.330 s |
| 06 | 31.607 | 31.607 | 31.827 | 220 ms | 220 ms | Load returned at 33.727 s |
| 09 | 26.584 | 27.884 | 28.203 | 1,619 ms | 319 ms | Demand changed at 30.303 s |
| 10 | 58.616 | 59.316 | 59.537 | 921 ms | 221 ms | Load returned at 60.542 s |
| 12 | 26.214 | 26.214 | 26.433 | 219 ms | 219 ms | Demand changed at 27.035 s |

The delay from the first idle pair ranged from **219 to 1,619 ms**.
Changing throttle and reversing during attempts to recover delayed the
required three driven observations. Delay from qualifying onset was
219–320 ms, median 221 ms. Closing on changed demand leaves the physical
condition unresolved. On lap one the retrospective idle run lasted until
31.384 s, roughly a second after supervision stopped seeing sustained demand.

## Physical outcomes and feeder distribution

**S-curve derailment.** The operator saw the front wheels jump to the right
just past the far feeder. The motor stayed on the rails. With measured
differential near +7.215 V and target +7.30 V, far RMS fell from 238 to
111 mA and rebounded. Station share increased by 22.9 percentage points.
The shift at 168.136 s was flagged at 168.156 s. A contact-only rule would
have missed the electrical change associated with this partial derailment.

**3 foot failure.** The operator saw two wheels lift about one quarter into
the first turn, possibly lift again, then the car tip about three quarters
through and fall roughly three feet. The after-impact photograph shows
separated assemblies and the wheel unit marked 6. It cannot date the lift,
tip or impact. Median measured rail voltage from board entry to first low
load was +8.370 V. Target was +8.45 V.

| Time | Evidence |
| ---: | --- |
| 25.614 s | Far RMS fell from 208 to 90 mA over 200 ms. Station share rose from 35.9% to 55.7%. Review opened at 25.634 s. |
| 25.914 s | Far RMS rebounded to 364 mA. A single peak did not meet the sustained high-current criterion. |
| 26.114 s | A second share change opened another review at 26.133 s. |
| 26.214 s | First idle-like pair, Station 118 mA and far 52 mA. Nearest measured differential +8.397 V. |
| 26.410 s | First lower trigger report. |
| 26.433 s | Contact warning reached the observer. The first lower target stamp was within 1 ms of this receipt. |
| 26.463 s | Target reached zero. |

The 599.9 ms interval connects **two electrical sample timestamps**.
The initial review arrived about 580 ms before the first idle pair. The
contact warning arrived about 22 ms after the first lower trigger stamp.
The temporal relationship to wheel lift is unknown. Neither this interval
nor the two observed voltages establishes a safe speed, trip point or
warning interval before rollover.

On the slow laps, Station's share follows a repeatable pattern. The Phase 1
comparison found Pearson r = 0.921 across 44 shared elapsed-time positions
after excluding the cutout. On the second lap 32.1% of pairs were below
40% Station share. No rule fired between 49.648 and 101.039 s. The first
lap's abrupt shift at 26.484 s was flagged at 26.501 s. Four redistribution
reviews across the study took 17.7–20.1 ms after the later comparison pair.
The comparison itself spans about 200 ms. Equal shares can occur in
multiple locations, and idle offsets affect both readings.

## Controller and telemetry interruptions

In run 08 the first held report expired at 24.913 s. The observer raised
a gap at 24.914 s. Rejected trigger evidence began at 25.429 s and the
third rejection was observed at 25.796 s. The overlapping IMU heartbeat
exceeded one second at 32.403 s. The subsequent B toggle and neutral gate
occurred after the original input interruption. Acceptance resumed at
42.203 s observer time. The 16 deadline crossings are repeated gaps in
one disturbed period.

In run 10 the prior accepted A-held source stamp was 29.869 s. The next
source stamp was just 236 ms later, but Station processed it about 261 ms
after the prior stamp. The watcher observed expiry at 30.119 s. The
first rejected trigger at 33.573 s was flagged at 33.670 s, with acceptance
observed at 42.852 s. Electrical loss occurred much later at 58.616 s.

The two rejection delays were 367 and 97 ms. Across 17 controller gaps,
detection followed the 250 ms deadline by 0.1–29.3 ms. Address and stamp
joins distinguish explicit rejection from absent decisions. Station's
acceptance flag does not identify every gate or owner. These observations
cannot locate a Bluetooth, USB or network fault.

## False alarms, misses and sensitivity

- Six low-load reference windows had six matching warnings with no extra
  contact episodes. Both rejected-command runs were identified. No missed
  **labeled** low-load window was found. Unmarked hesitation, individual
  wheel lifts and the unsuccessful starting attempt cannot be scored.
- Four elevated-current warnings occurred on Station, one during the
  general drive and three after the first recovery. Three opened during
  requested acceleration and one during braking. Their delays were
  315–319 ms. Count these as four possible nuisance alarms if interpreted
  as overloads. There were no confirmed overloads, shorts, FF increases,
  meter overcurrent indications or independent sustained voltage collapses.
  Synthetic tests cover the signal paths. Real fault sensitivity is unknown.
- Four redistribution alerts clustered around three documented episodes.
  The second one in run 12 can count as a repeat alert. Their specificity
  for physical derailment is unknown. Neither slow lap provides an
  independent validation set. Overall physical precision and recall
  cannot be estimated from these recordings.

A sensitivity check replayed all 12 sessions under four alternatives.
Counts below describe review episodes. These are comparisons on the same
recordings. They do not establish calibrated margins.

| Alternative | Contact | Shift | High | Effect |
| --- | ---: | ---: | ---: | --- |
| Default | 6 | 4 | 4 | Baseline |
| 2 driven pairs, 10-point shift, 3 high samples | 8 | 4 | 8 | Added an unmatched first-lap alert at 3.803 s and split the cutout into two alerts. High warnings doubled. |
| 4 driven pairs, 20-point shift, 5 high samples | 5 | 3 | 1 | Missed the final low-load warning and delayed the first run 12 review to 26.233 s. |
| Require 2 successive share windows | 6 | 2 | 4 | Lost the S-curve review and the first run 12 change. |
| Narrow idle bands to 130 and 55 mA | 6 | 4 | 4 | Episode counts held in this sample. |

## Instrument limits and next evidence

All 12,918 A0 batches were clipped. No supply voltage estimate entered the
rules. The ACS37800 channels report windowed RMS magnitudes at about 10 Hz.
Their idle floors are about 0.12 and 0.05 A. Exact timestamps align the
published pair, with no independent check of internal window alignment or
pulse peaks. Station is meter 0 on the right of the HUD, far is meter 1
on the left. Share is a relative index only. Reverse native active power
was frequently zero in this wiring even under load. The register supports
signed values. A near-zero reverse wattage does not establish lost contact.

The two parallel capacitors per voltage divider leg were modeled as
10 µF plus 10 nF. The nominal 73.53 ms time constant gives about 220 ms to
95% and 339 ms to 99%. The 400 ms guard concerns electrical settling only.
There is no deconvolution or inferred wheel stop. The conductor snapshot can
lag its ADC batch. These sources cannot establish physical stopping time.

Keep the watch advisory. Collect synchronized visual timing for naturally
occurring hesitations and ordinary low-speed passes, including clean runs
with other loads. Check idle bands and normal starting currents per
configuration. Verify telemetry faults, overload indications and the
engage-only callback with synthetic or disconnected tests. Additional
physical failures are unnecessary for these checks.
