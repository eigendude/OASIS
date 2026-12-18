# Station train validation through v15

This is a dated record. For current commands and contracts see [Station train control](train-control.md).

**Station is running the replacement conductor and bridge at idle.** See the
[commissioning record](motor01-commissioning.md) for the hardware survey,
requirements, sequence, dispatch commands and rollback. No new physical
lap has been run. Earlier simulation, passive and historical results below
retain their original references. Use +40 mm for the physical study.

## Production feedback

At `89d783d2` the owner built a rail sample only when an independent
D4/D5 capture was fresh. No such instrument was installed. This blocked
both operations even with valid signed rail measurements. A strict
single-setting decoder could also fault a legitimate change. A later
good packet in the same tick updated the count but left the fault set.
Launch and acceleration both entered hold, wrote zero and released the
writer. A dropped trace row or dead recorder also ended the run.

### Evidence at each decision

| Evidence | Use and limit in control v15 |
|---|---|
| Demand and calculated PWM | The adapter checks the qualified bin and float conversion. A trace or ROS message records intent. A scored PWM labels the requested setting. Physical D5 count remains inferred. |
| Serial, MCU and timer | The bridge checks command age, continuity and ownership. A serial write measures transport. The current firmware supplies no acknowledgment of parser receipt, D4 level, Timer0 configuration or watchdog expiry. |
| Driver inputs | Optional timed diagnostics can identify polarity, stable duty, outliers and short pulses within a window. Only a bench capture covering the event could exclude a gap between windows. |
| Electrical response | Two valid taps in one ADC scan give signed, filtered rail volts. Equal-stamp, healthy meter pairs give individual RMS loads. Both sources expire independently at 250 ms. Invalid taps, driver faults, overcurrent and configured exposure limits protect the run. |
| Movement and scoring | Registered Station exposures witness motion and returns. The microphone is diagnostic. No electrical value can certify a circuit. Require three matched +40 mm crossings on one settled request with uninterrupted response for the flying pair. |
| Independent protection | Check polarity, loss of drive, load bounds and stopping on the actual setup before travel. Host measurements cannot interrupt a stuck driver, measure winding temperature or exclude an unseen jam. See [qualification by operation](motor01-commissioning.md#qualification-by-operation). |

A future firmware readback could bind a command sequence to parser
acceptance, timer output mode and compare registers, pin configuration,
direction and watchdog status. It would need validation against timed
hardware measurements. It still could not verify the downstream driver,
rail contacts or motion. No firmware change is needed for signed response.

[StationRun](../oasis_control/oasis_control/nodes/motor01.py) now constructs
`Rail(None, volts)` directly from the complete scan and its timestamp.
The estimator uses the demand curve only when measured volts agree.
It leaves `Response.applied` unknown. Zero allows ±50 mV. For forward
drive the consistency band is 88–96% of calculated bin-center voltage.
A compatible scan can support continued driving. A new setting needs
sustained evidence. [Motion](../oasis_control/oasis_control/train/control.py)
compares a nonzero change with the median of up to nine preceding compatible
scans. [Step](../oasis_control/oasis_control/train/electrical.py) requires
the correct sign and the larger of five ADC bins (67.175 mV) and half the
expected loaded change (0.92 × the change of bin centers). Adjacent groups
of nine at fixed demand in the 14 recordings below shifted by up to four
bins (53.74 mV), with per-run 99th percentiles at most three. The half-step
threshold requires a response proportional to larger requests. Neither
threshold is a confidence interval. Tiny steps may be unresolvable.
Supply or load changes that imitate a persistent voltage step remain
indistinguishable without independent evidence. Never claim a timer count.

Require at least three distinct compatible source times spanning four tap
constants (294.12 ms). Keep the baseline test active for the whole setting.
A mismatch lasting 250 ms stops drive after the 544.12 ms onset allowance.
A new command that still has no coherent response after another 294.12 ms
also stops. Reverse rail below −50 mV, over-limit voltage, alarms, input
expiry and watchdog enforcement stay independent. An increase waits for
current matching inputs, settled response and loaded feeders below both
the suspect threshold and the next setting's limit.

### Source-time scoring on v15

At `12a9091e` a live dip cleared the pending electrical window before the
camera watermark reached an earlier crossing. Now a bounded ordered list
retains rail scans, pairs, changes and qualification events. Each crossing
consumes records through its own interpolated exposure. Otherwise the
cursor trails the optical watermark by one bracket span. A conflicting
or incompatible observation breaks the chain at its source time. Gaps
of 250 ms lose coverage. Live safety never waits for historical scoring.
A relaunch clears optical arming when the cursor reaches the new launch.
A released owner can drain delayed observations without issuing decisions.

The [regressions](../oasis_control/test/test_station_scoring.py) use
the production adapter, a synthetic plant, voltage-only observations
and the +40 mm plane. These are **simulation** results.

| Case | v14 | v15 |
|---|---|---|
| Clean 59, edges 40.57635, 80.25135 and 119.92635 s | 64 at 126.00 s | Same two 39.675 s intervals and change time |
| 2.486 V at 122.00 s | One false exclusion, 64 at 247.05 s, 121.05 s and 3.0518 extra circuits, no zero | No false exclusion, extra time, extra circuit or zero |
| Same dip at dispatch | Live confidence needed | Both laps retained, 64 at 126.35 s after settling |
| Stuck at 59 or 64 with one positive ADC bin | Two false 64 laps and two false 68 laps across the two tests | Zero false laps, protective zero after 550 ms in each test |

The stuck tests use overlapping 25–49 s bounds. The voltage excursions
were 2.713883 → 2.727318 V and 2.901974 → 2.915409 V, each reverting
on the next scan. All 30 ordered transitions among 55, 59, 64, 68, 72 and
75 cover unchanged output, one-bin noise, nominal response, slower settling,
35 mV supply variation, loss of feedback and reversion. The upper settings
are synthetic. No operating envelope follows from the tests.

Injections on the last tick before and first tick after each of the three
edges matched when delivered in order or reordered by 150 ms. A bad last
scan before an edge leaves the edge unqualified. After an edge the prior
interval survives. Interrupting a required interval cost 41.70–121.05 s
to earn a new consecutive pair. Dropping just that scan and image cost
0–50 ms where coverage remained. Longer gaps across each crossing were
tested separately. See `matrix.csv`, `baseline.log`, `corrected.log`
and `variation.log` under `~/.local/state/oasis/motor01-scoring` on the Mac.

Replaying the real ADC callback for fixed +40 mm intervals on L47, L48,
L65, L67 and L80 gave 2,209 complete scans at 0.88583–0.95000 of the
calculated target. Nine additional recordings (L37, L46, L53, L54, L58,
L60, L61, L66, L81) gave 5,981 settled scans with three isolated low
outliers and no consecutive misses. These records cover inferred
53–58 only. The replay and inputs are indexed by `scans.py` and
`scans.log` under `~/.local/state/oasis/motor01-feedback` on the Mac.

### Transition and worker regressions

The [receiver tests](../oasis_control/test/test_station_feedback.py)
slide an 8 ms capture across a Timer0 boundary at all 32,000 offsets.
Each period has 4,096 samples and a nonzero high width of 16 × (PWM + 1).
Stable 0, 59 and 64 decode correctly. Counts below describe the strict
decoder on synthetic mixed windows, never the chance of a failed lap.

| Change | Undecodable windows | Fraction | v14 false faults |
|---|---:|---:|---:|
| 0 → 59 | 24,576 | 76.80% | 0 |
| 59 → 64 | 23,807 | 74.40% | 0 |
| 64 → 59 | 23,807 | 74.40% | 0 |
| 59 → 0 | 25,536 | 79.80% | 0 |

The socket is disabled by default. When enabled, the receiver keeps the
diagnostic capture clock separate. During a commanded change it allows
the previous count or an ambiguous window for at most 250 + 8 ms.
Missing, stale or ambiguous captures supply no independent count.
Wrong direction, continuous high and unexpected stable output still
fault even if a good packet immediately follows. Separate tests exercise
the owner through dispatch, zero, loss of authority and the full synthetic
ladder with no pin data.

Recording is nonblocking. A dropped row or recorder exit during the run
marks the trace incomplete. A new file cannot repair the missing evidence.
Reject broken sequences for replay and verify surviving intervals separately.
Worker replacement runs off the command clock with retries at least three
seconds apart. Observer failure clears the admission pose. Missing views
affect scoring, approach and progress limits. Neither worker renews demand.

On Station the isolated v14 conductor and bridge used synthetic sensors,
loopback DDS and a pseudo-terminal without a sampler. All 77 active frames
among 596 matched the decisions. Maximum decision-to-terminal time was
34.090 ms and maximum active renewal gap was 80.312 ms. Killing the
recorder preserved demand, marked trace loss and started a new worker.
Local stop, manual takeover, ADC expiry and B stopped the test segments.
Killing the owner left 6.788 s to the next zero including replacement.
The simulated watchdog expired and the restarted owner stayed idle.
The B latch survived replacement. These are software measurements.
Physical pad delivery, watchdog cutoff and movement remain unverified.

## Decision and output timing

### Incident at 02:01:40 PST

In `train-progress/long.jsonl` time zero below is the dispatch of cycle
12,927. The stored wall stamp follows input draining. It does not give
the wakeup or exact dispatch time. The differences below use monotonic gaps
and the measured elapsed time from waking to dispatch.

| Cycle | Wall seconds within minute after input | Start relative ms | Work to output ms | Output relative ms | Disconnected plant |
|---|---:|---:|---:|---:|---|
|12,927|40.429177|−2.462|2.462|0|55|
|12,928|40.484660|53.703|170.243|223.946|55 proposed, zero applied|
|12,929|40.680439|249.318|1.856|251.174|55 accepted|

The second cycle exceeded the 100 ms control budget by 70.243 ms.
Three 50 ms opportunities were skipped. Zero arrived 26.054 ms inside the
nominal 250 ms limit and lasted 27.228 ms. Active-to-active spanned
251.174 ms with that intervening zero. No motor DDS writer, admission gate,
PTY or Uno participated in this miss. It says nothing about actual expiry.

The delayed iteration took two zero rail rows (callback entries 40.450407
and 40.456777) and one feeder pair (40.467707–40.467782). No image callback
ran on that thread. The next view callback in another process spanned
40.501985–40.656704. Info, feeders and rail updates continued. The old
loop drained IPC, evaluated both passive and synthetic paths, wrote the
plant, then sent its trace to a separate process doing per-row fsync.
The decoder and control processes do not share a Python interpreter lock. The four-core
02:00–02:10 sample showed 75.96% user, 23.94% system, 0.09% idle, zero
reported I/O wait, 24 runnable and 6.34 GB available. Two concurrent
compilers and camera work competed for CPU. No matching kernel failure
was found. Peak whole-cycle work was 186.987 ms and peak wall less thread
CPU was 154.236 ms. These bound the bad dispatch to at least 16.007 ms
thread CPU. The original trace cannot assign exact CPU, GC, preemption,
storage or wait time to that row.

### What changed and what failed

Keep each fresh 20 Hz decision. A 49 ms interval formerly suppressed
a legitimate renewal. This separate writer defect did not cause the
disconnected miss. Keep zero first, writer identity, monotonic age,
bridge 100 ms gate through async dispatch, 250 ms continuity and the
independent MCU cutoff. No stale refresh task. The conductor runs one
controller in the serialized input timer. H.264 and trace I/O have separate
processes. Observe wake, preparation, thread CPU and elapsed time together.

The first two 1,260 s detached runs on Station used two concurrent C++ `-O2` builds,
live shared H.264 decoding, sensor subscriptions, disk logging and the
running split services. The separate test network and IPC namespaces had
loopback only. Variable observation delays and synthetic electrical feedback
drove the real StationInput, adapter, StationManager, Fast DDS, bridge gate,
MotorWindow, Telemetrix asyncio and PTY. Feedback in this duration test
followed the plant's proposals. Count every missing terminal write against
the run, regardless of simulated success.

**First run failed.** Both test processes had nice −5 inside the user load.
25,199 decisions, 25,148 active, zero local dispatch misses. Median/p95/p99/max
through publication were 3.480/10.629/16.150/36.144 ms. Wake delay peaked
at 28.349 ms. The slowest decision used 2.579 ms thread CPU with 33.356 ms
of reported run queue wait. Two slots skipped. Source gaps peaked at
90.307 ms. Of 25,184 D5 callbacks, 24,449 reached async submission and
24,444 reached the terminal. Five admitted writes expired before serial
dispatch. At 02:45:12.141292 and .190661, callback ages reached 108.406
and 123.338 ms, including 96.017 and 115.093 ms after DDS receipt.
The first broke continuity. 735 commands including those two were refused
until zero, a **36.754 s** gap from active output to zero. A real watchdog
would have had time to expire. The 171.357 ms maximum between adjacent
nonzero frames hides this failure. No local receiver GC event coincided.
Another private conductor test also ran then. The separate passive log
lost 272 rows and one worker exceeded the join timeout. Replay rejected it.

Among delivered active commands in the first run, median/p95/p99/max
milliseconds were 12.711/31.595/48.202/96.995 from publication to serial
dispatch and 16.352/37.989/59.142/182.215 from decision to PTY. These
use ordered frame and deadline matching, excluding the missing commands.

The second run separated the endpoints from compiler sessions in a normal
Linux systemd CPU group with weight 200 and nice −5, matching the bridge
policy. The staged control unit requests the same policy. No real-time
scheduling, CPU reservation or fleet idle period. The bridge bench now
waits on ROS events with a fixed exit timer, removing per-wait timeout
timer creation. The recorder batches storage barriers at 250 ms and syncs
on close. An incomplete trace remains invalid.

**Second run failed at the receiver.** No slots skipped and no control
dispatch misses in 25,201 decisions. All 25,151 active decisions reached
DDS. For the two rejections on age, publication-to-receipt was only
0.653 and 3.630 ms. The receiver's generation-2 Python collection ran
03:06:17.151130–17.347951, 196.821 ms wall and 125.860 ms thread CPU.
It overlapped the missed serial submission and both delayed callbacks.
Gate ages reached 155.178 and 118.527 ms. Two queued writes expired
and 2,915 were rejected until zero. This left 145.871 s without a new
terminal write. The synthetic plant still parked. Discard that result.
The passive recorder lost 786 rows, concentrated around concurrent OS
package activity. All its workers exited normally. Its trace failed replay.

The extra measurement lists in that test retained per-event Python objects.
Repeated full collections on Station used 74–80 ms of thread CPU after
bridge imports alone and 92–103 ms with 13,582 records per list.
Switch the bench to preallocated byte buffers and encoded sender records.
In the staged Station bridge and opt-in conductor, collect once and freeze
the static import graph **before** ROS initialization, serial ownership or
worker creation. Runtime cycles remain collectable. The original miss has no
GC trace. The later event proves a failure mechanism in a different run.

**Bounded trace repeat, 1,260 s.** With the v3 install and two compiler
loops (69 completed compilations), all 25,185 D5 frames matched, including
25,150 active. No missed slots, 100 ms deadline violations or 250 ms
renewal gaps. Maximum decision-to-PTY was 79.989 ms and maximum
active-to-next gap 106.053 ms. A 288.370 ms generation-2 pause ended
3.929 s before first active output. The accompanying shared-camera trace
replayed 25,197 cycles with 15,313 decoded frames, 12,551 pairs, no
recorder losses and all live outputs zero. Its 15,131 rail publications
had 29 source gaps ≥250 ms, maximum 410.723 ms. Those publications
are downstream of the old conductor. The staged path reads the ADC
callbacks directly, with unchanged expiry. This is a remaining physical
continuity risk.

**Staged v4, 1,260 s.** A separate namespace overlapped the v3 run and
its camera and two compiler loops for about 18 minutes. Two compilation
loops covered the remaining interval. The installed-conductor exercise
also overlapped. Both endpoints used the staged pre-ROS import collection
and freeze, nice −5 and CPU weight 200. Force 12 full collections per
process during active output. The longest took 12.501 ms in the sender
and 8.365 ms in the receiver, with thread CPU maxima of 3.146 and
1.806 ms respectively. The receiver tracked 1,084 objects before export.
The 25,201 decisions included 25,152 active commands. All 25,186 D5
frames, including 34 zeros, arrived in order. Zero skipped slots, gate
rejections, expired writes, 100 ms misses or 250 ms gaps.

| Interval, ms | Median | p95 | p99 | Max |
|---|---:|---:|---:|---:|
|Scheduled wake delay|0.294|4.285|7.407|32.300|
|Decision spacing|50.001|53.122|55.752|77.151|
|Decision through publish|1.751|7.356|11.157|25.262|
|Thread CPU|1.445|1.966|2.371|5.302|
|Run queue wait|0.192|5.994|9.756|23.702|
|Publish to ROS callback|5.720|14.472|20.725|48.366|
|Age at gate|6.428|15.389|21.880|49.536|
|Active publish to serial dispatch|11.724|25.161|35.262|64.365|
|Serial dispatch to PTY|0.987|9.803|14.314|50.641|
|Active decision to PTY|15.808|31.225|41.893|79.818|
|Active PTY to next, including zero|49.965|65.275|73.669|117.931|

These are nearest-rank distributions. The longest control iteration
spent 1.556 ms on CPU and 23.702 ms runnable. The worst terminal gap
left 132.069 ms to nominal expiry at this endpoint. A PTY stops short of
USB, MCU receipt and applied pins. The test bounds observed behavior under
load. It gives no hard real-time guarantee or credit for a physical lap.

### Installed services on 18 December

The installed runtime is in [the commissioning record](motor01-commissioning.md).
With v11 and two simultaneous C++ compiler loops on Station, the live
idle conductor answered 2,348 local status requests over 240 s
including disk syncs. Eighteen compilations finished. The input reports
below are ages at the idle conductor. Idle has no applied-pin input,
no active command sample and no right to renew traction.

| Interval, ms | Median | p95 | p99 | Max |
|---|---:|---:|---:|---:|
|Camera age|654.434|791.812|928.592|1191.606|
|Equal-stamp feeder age|93.252|147.461|168.998|213.311|
|Differential ADC age|72.711|128.565|152.066|199.005|
|Local status round trip|31.878|62.843|80.426|120.450|

Every sample reported idle, zero PWM, zero duty and zero measured
differential. No timeout or bridge ping failure. These observations
describe finite idle load. Delayed images enter the existing history.
An expired required electrical pair cannot advance the drive decision.

The paired loaded test ran an additional copy of the installed conductor
and bridge in a private network and IPC namespace. It used a simulated
Uno on a PTY, feeder and pin emulation, one-to-two-second delayed H.264,
recording and a concurrent C++ compiler. Test demand held 57 with an
artificially long breakaway limit. No real outputs were connected.
The test terminates on loss of feedback, without retrying demand.

- Earlier runs had receiver logging overhead. A v5 trial expired ADC
  feedback after about a minute. With fixed storage v6 received all 2,638
  active writes but expired a feeder. The maximum decision-to-PTY time
  was 100.559 ms. Serial admission precedes PTY observation. Two extra
  compiler loops alongside two stacks caused v8 to refuse one launch.
  With one loop, v8 delivered all 5,513 writes before feed expiry.
- v11 with a background package build delivered all 7,169 active writes
  in order over 368.974 s before a hold at sequence 7,219. Last usable
  pair age was 155.2 ms at 7,218. The next tick came 103.8 ms later
  without a usable replacement. The prior pair was now about 259 ms old.
  The command channel remained inside the watchdog window. The earlier
  fixture did not time each publish, so the exact source of that missing
  pair is unresolved. Record both sides of publication on subsequent runs.
- The controller timestamp after dispatch follows the asynchronous write
  request. An independent PTY can observe a frame before that timestamp.
  Use decision start to PTY, compare in order and include the transition
  from active to zero. Do not infer a negative transport delay.

| v11 paired diagnostic, ms | Median | p95 | p99 | Max |
|---|---:|---:|---:|---:|
|Decision spacing|50.624|71.579|87.066|148.367|
|Decision through dispatch|7.930|18.860|25.493|40.156|
|Thread CPU through dispatch|3.678|5.224|5.969|8.363|
|Decision to PTY|24.709|49.387|63.814|94.646|
|Active receipt to next including zero|50.764|82.458|100.965|185.149|

### Earlier v12 pairing

The private v12 run lasted 481.650 s from first to last active decision
with 23 completed C++ compilations, trace recording, one-to-two-second
delayed replay images and all four real service processes at idle. The fixture
now logs start and completion of both feeder publications to a fixed
buffer. It omits unused ADC object construction and caches at most four
synthetic pin blocks. The PTY sends its own ADC packets. This trial did
not also build a release or run a second compiler. The different loads
prevent attributing the prior failure to any one change.

All 9,559 active decisions matched 9,559 consecutive PTY D5 frames
at synthetic 57. There were 9,785 D5 frames in total. No intervening
zero, 100 ms decision-to-PTY miss or 250 ms renewal gap. Local stop
produced zero 70.835 ms after the last active receipt. No ping failure
in the live bridge. The experiment tests fresh decisions, without
measuring physical motion, UART arrival or pin cutoff.

| Interval, ms | Median | p95 | p99 | Max |
|---|---:|---:|---:|---:|
|Decision spacing|49.983|64.768|78.230|120.968|
|Decision through dispatch|5.355|14.326|20.281|37.782|
|Thread CPU through dispatch|3.541|4.790|5.558|7.523|
|Decision to PTY|19.091|41.335|54.149|83.313|
|Active receipt to next including zero|49.944|76.801|91.036|140.596|
|Feeder publisher processing|3.734|10.140|13.906|25.300|
|Feeder source spacing|99.987|108.901|117.033|151.999|
|Feeder age used in active decisions|75.862|112.833|155.967|228.040|

A 120.968 ms decision spacing includes scheduling and the preceding
cycle. It differs from the 37.782 ms maximum work through dispatch.
Feeder age left only 21.960 ms to expiry in the worst observed decision.
Continue enforcing expiration even under overload. The earlier sustained
21-minute test used a different entry point. The full deployed pair
has no successful 21-minute loaded qualification in this record.

### Live camera interruption

The live encoder stopped producing images around 04:47:09 PST during
that test. The real conductor kept reporting an increasing image age.
A second subscriber saw neither H.264 nor CameraInfo. At 04:52:26 the
age exceeded 317 s. A worker in the active component container was
waiting in the VideoCore DMA buffer import path during V4L2 queueing
on video11. This establishes a blocked call, without identifying its
trigger. Replay kept supplying the isolated pair. Do not count the
whole interval as simultaneous live camera coverage.

A camera-only restart restored output. Station retains hardware encoding
with a keyframe per exposure. Software encoding defaults to a longer
keyframe interval. The camera unit now sends the
[systemd watchdog](https://www.freedesktop.org/software/systemd/man/latest/systemd.service.html#WatchdogSec=)
a notification only for a nonempty keyframe with an advancing exposure
less than a second old. Timeout is 45 s, independent of the motor
watchdog, measurement validity and traction decisions. The camera
monitor does not issue motor commands. The conductor still validates
calibration and decoding. The [commissioning record](motor01-commissioning.md#camera-recovery)
covers the induced freeze and recovery.

## One physical reference

Use the rear stripe end at `PANEL_ROW`, projected by
`tracking_pixel_to_board_right_down`, crossing **+40 mm right of print
center**, moving left. The registered 8×6 grid, 201 mm face offset and
0.649 px registration residual apply to this camera and consist. Recheck
alignment after movement. The midpoint of +105 to −25 mm leaves 65 mm on
each side. Two clear exposures arm a passage. Ignore entry beyond +105,
bracket above +42 and below +38, interpolate exposure time, and use
120 mm/s² empirical curvature, 1 s maximum span and 50 ms error limit.
Rest and the parking goal stay in print coordinates. Never mix planes.

Reprocessed all 71 compatible native `caml*` sets from L31 onward, 100,159
JPEGs. Set aside the seven previously used clips L37/43/46/47/48/65/67
(20,912 frames). In the other 64 clips (79,247 frames), compare one-to-one
with decreasing dense motion-export brackets ≤200 ms apart, within 500 ms.
The export and board landmarks share the optics. This tests new recordings
and processing, with no independent claim of absolute physical accuracy.

| Held-out rear plane | Raw / armed detected | False | Mean signed / SD / max absolute ms | 65% loss with delay, detected | p95 / max absolute ms |
|---|---|---:|---:|---:|---:|
|Center|11/18 · 11/11|0|+0.110 / 0.348 / 1.211|128/220|5.383 / 8.414|
|+40|12/19 · 12/12|0|−0.339 / 1.145 / 2.820|191/240|29.986 / 102.868|

Seven departures lacked a prior clear pair. Both planes found 12/12
on the seven earlier clips. The thinning test repeats the same 20 masks
per clip with 0.1–5.9 s shuffled delivery. Zero unmatched detections.
L60 was coasting across +40 after demand went to zero, with no supported
center interval. On ten matched passages with unchanged nonzero requested
count and rail above 1 V around the crossing (±1 s, ≥1.7 s coverage),
center recovered 114/200, +40 recovered 164/200. P95/max absolute errors
were 5.348/8.414 and 24.749/41.228 ms respectively. Choose +40 for higher
coverage, accepting greater interpolation scatter. Repeated masks test
delivery sensitivity only.

Historical seconds below preserve each reference. Board is the recorded
mission landmark, native is archived occlusion exposure, center is the
current bracket scorer at zero, and +40 is the selected scoring plane.
Counts are inferred from fixed requests between the +40 marks.

| Run | Count | Board | Native | Center | +40 | +40 minus board ms |
|---|---:|---:|---:|---:|---:|---:|
|L47|53|48.521482|48.523956|48.526432|48.527977|+6.496|
|L48|55|44.793157|44.791452|44.741282|44.738079|−55.078|
|L65 first|57|42.529981|42.525080|42.396829|42.411432|−118.549|
|L67|57|41.866166|41.858617|41.852147|41.847526|−18.640|
|L80 first|58|43.062944|—|43.011683|43.025173|−37.771|

L67's two +40 marks follow the recorded landmarks by 726.513 and
707.873 ms. The original dense rear center result remains 41.847107 s.
The scorer's ±2 mm exclusion changes that interval by 5.040 ms. The two
57 examples at +40 average 42.129479 s with 0.281953 s population SD.
Exclude L60 and the mixed second L65 and L80 intervals. Isolated inferred
59 returns in L88, L90 and L109 do not establish a pair. No setting has
been physically qualified on the new controller.

## From D5 to a witnessed lap

Positive travel is left in this setup. The existing [bridge](motor-pwm.md)
truncates 1023 × float32(0.020527 × |requested V|) to an Uno count (0–255).
Use `center_mv` to request the middle of a bin. D4 sets direction separately.
A conductor publication establishes intent. Neither D5 acknowledgment nor
shaft speed is available. A3/A4 divider reconstruction and differential gain
0.9825 give signed filtered rail voltage. A0 has saturated at 18.134 V and
A1 reports tap voltage without calibrated current. Neither protects the motor.

The two ACS37800 meters report windowed RMS amperes at about 10 Hz. Match
equal header stamps, retain each channel, and reject bad status. Station is
channel 0, far is 1. Grade, pickup and position change the split. Do not sum
RMS magnitudes or convert their ratio into distance. The Pololu brakes at
zero. In L29 the estimated 49.5 px after zero was only part of 133–134 px
after the decision. Neither is a transferable braking distance in mm.

The [camera](boxcar.md) sees a local 8×6 inner grid and the near panel about
201 mm in front of it. The camera worker uses the stored full and tilted
fits, projects cell centers into raw RGB, and checks alternating contrast
relative to the upper grid. It measures the registered stripe end separately.
A missing grid cannot identify a car. Two clear exposures arm a return.
The original leftward crossing at zero gives an interpolated print-center
exposure. The physical scorer uses the same rear coordinate at +40 mm.
The camera is normally clear for most of a lap. Use a clear pair after
launch to distinguish a return from departure. In L29 the entering edge
barely changed for 400 ms before regular advance. Keep the crossing armed
through this ambiguity. Require resolved motion on that return before
diagnosing a visible stall. The independent overload and unresolved-load
limits still apply. A changed print, camera or panel requires fresh calibration.

## What the archives establish

Local sources are `~/Datasets/Train/recordings.csv`, the later session
exports, `reports/phase-3/motor-01/characterization`, `reports/acoustics`
and the retained Motor 06 windows. See [measurement contracts](train-measurements.md).
The rebuilt Motor 01 boxcar, leftward, has these remeasured fixed-request
intervals in the selection below. Scatter is population SD within the sample.
Count is inferred. Endpoints use the rear coordinate, so a parking pass that
stops short of that plane does not complete an interval.

| Count | n | Request V | Rail V | Station / far mA | Mean s | SD s | Laps/s |
|---:|---:|---:|---:|---:|---:|---:|---:|
|53|5|2.552|2.322|89.8 / 113.0|48.403|0.760|0.02066|
|55|1|2.627|2.414|91.9 / 106.4|44.741|unknown|0.02235|
|57|2|2.740|2.507|92.1 / 109.3|42.122|0.275|0.02374|

The archived L67 landmark interval remains **41.866166 s** at 57
(0.0238856 laps/s). Reprocessing 2,878 native JPEGs and separately replaying
the motion export both gave 41.847107 s at the rear plane. L48 gave 44.741282 s.
The same camera registration returned only one rear point in L09 and none
in L22. Those earlier fixtures therefore use the archived motion estimates.
The subsequent L67 stale-view stop is a separate failure. No replay establishes
what a changed command would have done. The target is **20.000 s**, 0.05 laps/s.

In 300 ms nonoverlapping windows with measured rail ≥1 V, four or more
covered exposures and [indexed acoustic features](microphone.md), classify
≤2 mm range as stationary and ≥8 mm displacement as moving. Omit ambiguous
windows. These are correlated local observations, with ramps and short
stops included. They cannot validate off-camera stall detection.

| Candidate | False positives | Misses |
|---|---:|---:|
|Motion from PWM fundamental ≥30 dB above background|29/37 stationary|2/78 moving|
|Motion from Station >135 or far >65 mA|23/37 stationary|11/78 moving|
|Stationary from either feeder ≥160 mA|1/78 moving|31/37 stationary|

The thresholds challenge simple detectors. Audio has unknown USB delay and
gain dependence. L09 stayed loaded, L22/L23 were quiet and L82 moved through
low pairs. R106 reached 2.714 V without completing its move. R110 reached
−2.630 V, with 466/216 mA and no resolved advance. Its inferred count 61
lasted only about 122 ms. The Motor 06 derailment near +7.215 V and
**3 foot failure** near +8.370 V both involved far-current drops. The latter
rebounded to 364 mA. These operator labels supply neither warning time nor
a speed limit for a different motor.

## State at the control clock

[Motion](../oasis_control/oasis_control/train/control.py) uses explicit
monotonic seconds. [Timeline](../oasis_control/oasis_control/train/estimate.py)
retains exposure, receipt, completion and decision times. An ordered
four-second window holds 80 nominal decisions and about 60 images, capped at
100 of each. Accept up to 32 frames per tick. Replay the small optical
window from a committed pose, including any late insertion. Duplicates
have no weight. A disagreement at the same stamp invalidates that view.
Overflow breaks correspondence. Later measurements can still reach the independent
passage ledger. A correction never rolls back a command or the clock.

Every tick integrates local rear position and signed velocity from the
last usable optical segment through the intervening requests, rail
readings and independently known counts when available. For each held
segment, velocity approaches the count-specific speed exponentially. Integrate displacement as target
speed × elapsed time minus time constant × velocity change. Correct speed
by the measured fraction of nominal loaded voltage, bounded to ±10% while
the taps settle. Each missing or unknown required response makes that
projection unavailable. Outside view retain the last evidence, with
conditional lap progress from elapsed time and qualified pace bounds.
Absolute position, movement and hidden mechanical state can be unknown.

Start the error radius at 2 mm. Add 25% of predicted travel, half the
velocity sampling interval times accumulated speed change, command
mismatch and a 40 ms coast spread times speed at zero. From rest include
no breakaway. These empirical allowances carry no statistical coverage
guarantee. The estimator cannot certify traction from current or voltage.

### Independent approach checks

[Approaches](../oasis_control/oasis_control/train/approaches.py) pairs the
archived rear coordinate with the last prior demand and rail reading.
Forecast from two resolved advances to later withheld positions, replaying
the observed drive between them. This tests correction with known command
history. It cannot predict the effect of a different command. For L37/43/46
the largest rolling residual above 2 mm was 20.7% of predicted travel.
Round up to 25%. The historical model uses 105 mm/s at 46 and 210–235 mm/s
at 53–58, 0.5 s acceleration and 60 ms braking. The five observed approaches
to zero at 46 have only 4–7 powered rear samples each. The last powered
sample and first zero sample bracket the command change at frame resolution.

| Held-out L47/48/65/67 endpoint | Pairs | Median / p95 / max absolute error, mm |
|---|---:|---:|
|Rolling, <150 ms|207|1.19 / 3.46 / 4.53|
|Rolling, 150–350 ms|243|3.56 / 10.33 / 14.32|
|Rolling, 350–600 ms|198|6.28 / 15.05 / 21.44|
|Rolling, 600–1,000 ms|55|15.38 / 25.09 / 29.18|
|Still at 46, through 267 ms|11|0.77 / 3.27 / 3.27|
|From 46 through zero, up to 2 s|199|1.66 / 5.91 / 5.91|

All 913 overlapping comparisons fit the radius. They are correlated.
Only L47 and L48 contribute the low-speed holdout. Many later endpoints
are stationary. There is no moving two-second validation. The largest
rolling holdout horizon is 867 ms. The historical and synthetic models
have separate speed and braking tables.

For scoring, thin each measured pass and compare against its dense
interpolated edge. In 225 held-out brackets of 500–800 ms the maximum
shift was 35.4 ms, below one tick. In 28 wider brackets through 1 s it
reached 52.7 ms. The live pose retains the 800 ms rule for a sign change
outside both noise bands. Velocity and near-zero trend still need ≤500 ms between
corresponding points. These gaps refer to exposure separation, independent
of delivery time. The L67 fixture gives identical nanosecond crossings for
all six fixed delays and mixed, shuffled delivery with a duplicate.

## Control contract and failure review

| Maneuver | Evidence and consequence |
|---|---|
|Stationary verification|A covered panel within 2 mm for 333 ms after confirmed electrical zero. Preserve it while zero remains uninterrupted.|
|Breakaway|Require authority, endpoint, forward clearance, paired feeders and zero at rest. Evaluate only after signed rail response. A loaded failure permits one higher qualified effort.|
|Departure|Two resolved advances witness movement. Keep launch torque through the grade even if those images arrive late.|
|Acceleration|Propagate the changed drive with inertia. Exclude transitions from steady laps.|
|Cruise|Renew only on a new decision with independent electrical protection and clearance. No camera or controller heartbeat.|
|Off-camera travel|Maintain conditional progress. A sustained abnormal load limits exposure even where the cause is unresolved.|
|Return|Two clear views arm a decreasing rear crossing. Leaving a stationary covered mark does not count.|
|Scoring|Finalize the passage ledger six seconds behind the control clock, eight under observation pressure. Split electrical aggregates at that edge. Bound unsuccessful attempts.|
|Speed change|Confirm the requested step and settled rail response, then establish a new same-setting anchor. No mixed-drive credit.|
|Approach|After the 55 reference, reserve four acceleration constants and panel travel before the earliest next pass. Select a slower qualified count if the projected stopping band is too wide.|
|Braking|Require independent through clearance, an armed moving rear, two advances and settled approach drive. Project position now and coast to rest. Brake when the next tick would pass the goal and the full stop interval fits. Otherwise continue to a supported opportunity.|
|Parking|Verify post-brake zero and covered rest inside tolerance. Hold at zero if unverified.|
|Recovery|A lost endpoint, authority, required feedback or missed renewal gives zero. Require fresh zero and clearance, plus rest or a supported unseen restart after witnessed departure. Retain direction, drive history, pose and coast. Manual, E-stop, thermal, overcurrent and confirmed mechanical incidents latch. No automatic reverse or pickup reseat.|

The forward-only [motor adapter](../oasis_control/oasis_control/train/motor.py)
runs inside the existing serialized StationInput owner. It requires an
explicit set of qualified counts including launch, retry and both approach
settings. It checks bin conversion and Station's voltage ceiling. At
measured zero it establishes D4 and sends a fresh D5 zero. It checks
monotonic decision age again at dispatch. A manual claim or E-stop releases
the study before any subsequent command. An idle pad cannot claim it.
Only the installed Station override plus explicit local dispatch selects
the adapter. Startup and passive observation never select a study.

Station's refresh period is 50 ms. The [bridge](motor-pwm.md) requires a
fresh zero, advancing writer time, under 100 ms to dispatch and continuity
under 250 ms. The Uno watchdog covers partial frames. In
[simavr](../oasis_mcu/test/README.md) the last rise was 249.8682 ms from
final frame start. Rail feedback expires after one watchdog interval.
Feeder pairs allow two 10 Hz periods plus a tick. The differential response
gate allows four 73.53 ms filter constants plus one watchdog interval.

**Failure classes.** L67/L107/L109/L117 motivated source-time replay.
L90/L97 retain newest valid electrical inputs and independent expiry.
L87/L89/L110–112, R86 and L96 motivated isolated control and removal of
supervision, wireless and camera renewal dependencies. R88/R93 motivated
retaining rest evidence. R46/R47, R76/R77 and L115/L116 motivated sustained
drive and cumulative retry limits. L82, R81 and R85/R105 rule out location
gates and instantaneous contact diagnoses. R106/R110 show why more torque
cannot be unconditional. OS starvation, unseen pickup loss, hidden jams
at ordinary current and sudden rollover remain possible.

## Motor 01 and cost

[Study](../oasis_control/oasis_control/train/motor01.py) accepts only a
supplied ladder. Three matched same-direction crossings produce two
consecutive laps. Demand changes, interrupted output and unresolved response
break the chain. Ambiguous edges earn no credit. The first settled crossing
anchors a new window. The slowest qualified time must be less than twice the fastest
to reject doubled intervals. Continue while both measured laps leave room for
their spread, peak load stays in bounds, mean time improves and exceeds
20 s, and a higher qualified count exists. Run a lower setting before an
independent repeat of the fastest clean pair, then 55 and parking. The
controller retains two laps, cumulative outcomes and a finite time budget.
Offline reporting keeps isolated measurements as well as successful pairs.

The following limits belong to [simulation](../oasis_control/oasis_control/train/simulate.py).
The 6.4 m route, drag, 0.5 s acceleration, 120 ms braking time,
current limits, ±20% pace bands and higher-count table exercise decisions.
55 and 57 use historical pace anchors. The 3.1 s start allowance covers a
3.071 s observed start. The retry model limits suspected stall time to two
such starts and cumulative squared duty × seconds to one loaded slow leg.
These values do not establish safe energy, temperature or speed.

### Original plant results at 8d2e38e7

| Simulation | PWM pairs in order | Elapsed / driving / zero s | Returns / launches | Laps/h | Avoidable stops/lap | Rest mm |
|---|---|---|---|---:|---:|---:|
|Clean|59, 64, 68, 72, 75, 72, 75, 55|736.60 / 735.60 / 1.00|1/1|78.20|0|56.57|
|Faults|same, 16 scored laps|894.85 / 891.85 / 3.00|3/4|64.37|0.125|56.49|

The plant integrates proposed drive time up to watchdog cutoff. Detection /
zero-to-witnessed-motion / interruption-to-return took 3.10 / 0.50 / 42.10 s
for loaded start, 0.25 / 19.35 / 24.20 s for rail loss and 0.30 / 8.70 /
13.30 s for a freeze. Motion can precede its witness. Resumed progress
cost 42.1 physical and 37.5 software seconds, excluding lost scores.
Acquisition took 0.35 s. No manual or Codex events were injected in these
runs. The fastest simulated pair was 20.137 s at 75. The 20 s target remains
open. The adapter test completes the variable-delay study through the
existing StationManager and MotorWindow using in-memory publisher doubles.

### Original delivery trials at 8d2e38e7

[Trials](../oasis_control/oasis_control/train/delays.py) sample the plant
at 20 Hz with nominal 15 Hz exposures or repeated measured intervals and
source ages. All 21 schedules parked. The zero-delay comparison takes
736.65 s. The synthetic crawl at 38 gives 16 mm/s and costs about 130 s
versus the faster approach at 46. Its ability to sustain motion on this
route remains unproven. The target rear position is +50 ±15 mm. Repeating
a short trace can synchronize with lap timing. These time costs apply to the sampled scenarios.

| Delivery | Extra s | Scored / excluded | Max lap error ms | p95 position error / radius mm | Signed rest error mm |
|---|---:|---:|---:|---:|---:|
|100 ms|130.40|16 / 0|0.33|1.14 / 14.12|0.52|
|250 ms|130.85|16 / 0|0.35|3.02 / 23.82|0.98|
|500 ms|131.10|16 / 0|0.35|5.94 / 42.40|0.88|
|750 ms|131.65|16 / 0|0.33|8.23 / 48.15|0.52|
|1 s|132.25|16 / 0|0.35|9.09 / 54.50|0.47|
|2 s|134.25|16 / 0|0.35|5.24 / 143.75|0.47|
|100 ms–2 s changing every 11 frames|130.70|16 / 0|0.33|5.04 / 31.09|0.52|
|One-second batches|131.35|16 / 0|0.35|5.73 / 40.97|0.98|
|Reordered|130.55|16 / 0|0.35|1.54 / 17.87|0.53|
|Every fourth frame dropped|130.90|16 / 0|0.44|3.33 / 26.24|0.47|
|Worker absent 35–85 s|209.85|16 / 0|0.35|2.97 / 23.63|0.76|
|First parking pass hidden for 20 s|537.90|16 / 0|0.35|3.01 / 23.82|0.98|
|Variable with three injected faults|289.15|16 / 1|0.27|8.74 / 35.33|1.09|
|Station 60 s baseline|130.75|16 / 0|2.36|2.80 / 22.20|0.56|
|Station 105 s compilation A|4,146.45|25 / 33|7.74|7.39 / 35.85|−6.65|
|Station 105 s compilation B|2,803.15|26 / 25|9.70|7.49 / 42.40|0.55|

The four earlier Station traces cost 131–367 extra seconds. There were
zero camera-induced stops. Only the injected feedback loss and freeze
counted as avoidable interruptions. All three faults recovered. Truth
uses unwrapped plant distance. No accepted lap differed by a full tick.
Position statistics require both a projection and a visible powered
ground-truth point. At two seconds only 75 such points survive, versus
546 at 100 ms. No simulated error exceeded its radius in those comparisons.
The zero-delay rest error was +7.16 mm. None of this qualifies hardware.

## Original passive Station measurements at 8d2e38e7, December 18

Pi 4, Lyrical, Fast DDS, local raw RGB and CameraInfo, paired meters
and optional rail publications. The Python decision process uses
nonblocking datagrams and skips missed periods. Camera, electrical ROS
callbacks and recording run separately. At most 32 rows enter per cycle.
Backpressure can discard work. Sequence verification detects trace loss.
The observer has no motor client. It supplies no authority, clearance,
endpoint or count. A separate in-memory plant sees variable delay in
stress runs. The deployed checkout stayed at `87c5e03b` with split
drivers, bridge and control already running. No service was changed.

The detached 60 s baseline and 105 s load B returned 1,201 / 2,100 cycles,
433 / 228 poses and 569 / 984 pairs. All 1,956 rail publications and all
live PWM proposals were zero. This cannot establish electrical isolation.
The rear was near 66 mm. Load added two repeating C++ compilations,
fsync per row, camera delays and worker restart. The simulated stream
reordered 298 views. No recording rows were lost. Dispatch here ends
at the synthetic sink. It excludes DDS-to-serial delivery.

| ms, median / p95 / p99 / max | Baseline | Load B |
|---|---|---|
|Simulated renewal interval|50.01 / 52.46 / 54.44 / 56.55|50.03 / 56.65 / 60.68 / 70.64|
|Wake lateness|0.13 / 1.74 / 3.37 / 7.79|1.07 / 6.08 / 9.46 / 15.82|
|Cycle work|1.55 / 4.25 / 5.66 / 8.00|2.82 / 9.50 / 13.80 / 21.34|
|Work wall less thread CPU|0.00 / 2.28 / 3.64 / 5.69|1.44 / 7.68 / 11.93 / 19.07|
|Through simulated dispatch|1.23 / 3.36 / 4.97 / 7.67|1.22 / 6.29 / 9.17 / 15.91|
|Exposure age|158 / 179 / 194 / 210|370 / 781 / 997 / 1,166|
|Camera DDS to callback|6.65 / 11.27 / 13.77 / 19.67|20.53 / 149.31 / 326.68 / 501.67|
|Pair age|37 / 38 / 41 / 92|69 / 74 / 108 / 121|
|Rail publication age|27 / 51 / 54 / 60|31 / 62 / 71 / 158|

Load A overlapped the Mac Uno simulator build, with 2,100 cycles and
65.33 ms worst renewal. All 5,401 rows replayed on both hosts, including
with the revised scoring logic. The worst observed simulated renewal
margin was 179.36 ms. Wall less thread CPU includes preemption and waiting.
SSH ended after dispatch. The Mac remained online. There was no deliberate
network partition or real-time guarantee. The earlier 156–663 ms ages
and the larger compilation tail are normal inputs. Load B is retained as
exposure spacing and age in `oasis_control/test/train/delivery.json`. Its 26 scores
include isolated laps that could not form a consecutive pair.

**Before travel.** Establish output polarity and response, feedback
timestamps, containment, clearance, thermal limits and the deployed
watchdog and manual handoff with train motion prevented.
There is no count acknowledgment today. A duty request cannot fill that
field. Qualify grade starts, slow rolling and a missed pass under load,
then braking distributions at the actual approach settings, with
independent moving observations through the intended prediction horizons.
Verify pickup discrimination and failure protection. No camera-free stall
sensor, reverse maneuver or Motor 01 speed above 57 is qualified. The high-speed
ladder, parking tolerance and crawl are simulation inputs only.

## Progress and qualification

### Where the time went

Replayed the retained Station source spacings and decision ages with
8d2e38e7. The totals use the original zero-delay 736.65 s comparison.
The performance target uses **867 × 1.25 = 1,083.75 s**. The measured
normal schedule itself ran 867.40 s.

Charge each interval of simulated travel once, to the passage at its end.
The final three crossings of a setting supply the required anchor and
two laps. An earlier anchor that ultimately failed to form the pair is
charged as a broken chain. A valid isolated interval remains in the
measurements. Parking starts at the first tick after the reference pair.
Timing the last edge through that tick separately avoids counting scoring
latency twice. Numbers below are differences in seconds, rounded by row.

| Cause | A passages | A extra s | B passages | B extra s |
|---|---:|---:|---:|---:|
|Acquisition at zero| |1.050| |0.700|
|No sampled panel|26|831.267|18|406.849|
|Missing positive side|19|493.259|28|656.981|
|Missing negative side|10|241.281|19|480.704|
|Bracket over 800 ms|5|220.422|5|214.908|
|800 ms rounded above the comparison|0|0|1|26.450|
|Noise band without supporting trend|3|94.013|3|77.305|
|Earlier anchor, waiting for a new chain|33|1,062.783|25|589.139|
|Valid isolated interval|9|254.736|10|216.623|
|Required anchors, including drive changes|8|2.077|8|1.563|
|Final clean laps|16|0.022|16|0.030|
|Final scoring wait| |0.039| |0.049|
|Powered parking, including missed opportunities|2 misses|944.550|0 misses|130.250|
|Park verification| |0.950| |1.600|
|**Total**| |**4,146.450**| |**2,803.150**|

The 33 and 25 excluded intervals all spanned unscored passages.
Each costs its missing passage rows plus any broken chain above.
A separate cause row for these intervals would double count travel.
The same eight settings ran in the same order. No extra speed change,
scheduler stop, independent tracking rejection or late score contributed.
Extra circuits at a setting are already in the passage rows. The
500 ms rule affected near-zero trend support. At 806.195 s in B the
16-tick separation evaluated to 0.8000000000000682 s. A's 860.545 s
pass shows the other problem. The immediately following −1.346 mm
observation obscured a usable +23.269 to −25.451 mm bracket.

At the first missed dock in A, the predicted stop passed 49.62 mm at
4,066.95 s with only one resolved advance. When two were available
again the predicted stop was 31.22 ± 4.44 mm. On the second attempt
there were zero advances at 4,473.95 s and the first supported stop
was 39.90 ± 5.44 mm. Both failed the 50 ± 15 mm containment test.
The third opportunity supplied 42.98 ± 3.84 mm. Time successive
returns at +100 mm to split A's powered parking penalty into two
extra circuits of 407.0425 s each and 130.465 s of approach cost.
B's first opportunity gave 50.17 ± 8.24 mm and cost no extra circuit.

The original runs had a stationary panel. A and B retained 202 and
228 completed poses, all located. Each tick carrying a view had one.
At most 1.016 s in A and 1.166 s in B elapsed before the decision.
The simulator cycles 201 and 227 successive differences respectively,
omitting startup and the final unpaired observation. Maximum gaps were 13.797 and 9.665 s. The
simulator generated no additional capture, pre-processing, perception
or late-delivery failures. The physical breakdown upstream of those
poses is **unknown**. Neither exposure counters nor rejected frames
were logged. A missing simulated side cannot establish a missed
physical exposure. No moving train passed during these recordings.

### Evidence and limits

[Passages](../oasis_control/oasis_control/train/passages.py) orders both
readers independently of the four-second live cursor. It caps pending
views and each electrical buffer at 272 entries, accepts up to 32 views
per input per tick and drains at most 32 finalized views. Conflicts
destroy the matching observation. Overflow clears unresolved correspondence.
A clear pair after launch arms a passage. Clear observations witness
absence and need no velocity estimate. A missing stripe invalidates
its bracket. Two newly resolved signs can still measure the same pass.
A near-zero sample cannot erase the last definite approach. A resolved
reversal disarms. A correction can advance the next target but cannot
issue a past command. Crossing credit requires uninterrupted settled
power and the whole interval, including both timestamp allowances, inside
the single-lap band. A timing gap cannot create a crossing.

Use the secant speed v in mm/s and exposure span h in seconds. The
interpolation allowance is (2 mm + 80 mm/s² × h² / 8) / v. The
coefficient comes from the maximum equivalent curvature on L37/43/46
after allowing 2 mm, 53.3 mm/s², rounded up with margin. Reject above
50 ms or outside the tested 1 s span. This empirical screen can reject
a slow short bracket and accept a resolved longer one. It supplies no
confidence interval or qualification at the higher speeds.

Reprocessed 20,912 original SD JPEGs in L37/43/46/47/48/65/67.
The calibrated strip and full-image paths agreed. Compare against the
separately archived dense motion export with consecutive sign changes
within 200 ms. The independent replays share the same optics,
geometry and position sensor. Dense and shuffled 0.1–5.9 s
delivery each recovered 12/12 crossings, maximum difference 5.04 ms.
At 6.1 s without adaptation none survived. Removing ±700 ms around
each passage also yielded zero. Across 20 seeds, one in eight samples
gave 59/240, irregular 65% loss 147/240, and adding uniform ±2 mm
noise to irregular sampling 148/240. Maximum errors were 6.59, 9.33
and 15.70 ms respectively. No unmatched crossing was accepted.

On held-out L47/48/65/67, thin the JPEG positions before admission.
The 208 overlapping brackets through 1.2 s yielded the following errors.
Partial grid visibility persisted across these brackets. The data cannot
separate coverage from geometry or establish performance on another tilt.

| Slice | n | p95 / worst absolute ms |
|---|---:|---:|
|Through 200 ms|43|5.71 / 6.88|
|200–500 ms|72|6.40 / 8.19|
|500–800 ms|77|21.10 / 30.60|
|800–1,000 ms|16|36.88 / 46.26|
|100–150 mm/s|12|34.87 / 46.26|
|150–200 mm/s|100|30.60 / 36.88|
|200–250 mm/s|96|5.95 / 8.19|
|Side speeds differ by more than 40 mm/s|28|36.88 / 46.26|
|Smaller variation|180|10.50 / 23.27|
|Crossing in first / last quarter|7 / 145|0.40 / 0.40 and 32.39 / 46.26|

For partial coverage, count low-contrast checker pairs at each endpoint
and take the smaller count. At one, two and three affected pairs the
sample counts were 66, 102 and 40. The respective p95 / worst errors
were 34.87 / 46.26, 22.00 / 35.22 and 6.88 / 9.41 ms.

Random subsets of 2, 3, 4, 6 and 8 observations with a surviving
bracket through 800 ms gave p95 errors of 14.79, 6.89, 6.55, 6.40
and 5.95 ms. Worst endpoint perturbations of ±2 and ±4 mm raised the
maximum over all widths to 59.93 and 73.60 ms. The 80 mm/s² screen
accepted 182 of 208 clean candidates, including 67 beyond 500 ms and
none beyond 800 ms. Keep the live correspondence rule unchanged.

### Progress budget and parking

Report nominal travel and seconds since the best milestone, reliable
and rejected returns, loss reasons, interval exclusions and the missing
measurement. Nominal distance integrates model speed under demand. It
cannot establish motion. After one overdue opportunity or a broken
streak, consume timely secondary observations for live pose too and
extend future scoring retention from six to eight seconds. Never reopen
a finalized interval. A setting gets six slowest-lap durations plus
seven seconds of ordering and bracket allowance. Only a completed
stage resets that deadline. Parking gets two configured approach budgets
plus seven seconds. Exhaustion latches zero with a reason. None of these
budgets supersedes an earlier protective stop.

The simulated through profile holds 55 longer before a possible downshift.
Reserve four acceleration constants and 100 mm at the incoming approach
speed before the earliest return. The actual brake still needs resolved
motion, response, clearance and the full projected stop band. A witnessed
miss can return to reference speed on a separately qualified through
route. A completely hidden pass gives no such evidence. The 20 s blackout
still costs a slow circuit. Neither reversal nor a blind boost is qualified.

Across 90 leftward Phase 2E5 exports, the longest uninterrupted reported
count spans at 38, 42 and 46 were 54, 88 and 2,142 ms, splitting at
250 ms gaps. These are demand spans. They establish neither minimum
sustainable drive nor grade breakaway. The previous brief stops at 46
do not validate braking at 38 or 42. The model sees ±120 mm, leaving
only 70 mm before the +50 mm goal for observation, response and braking.
Check the real, asymmetric visibility window before relying on these times.

### Loaded delivery and paired replay

In a 1,120 s detached passive run, both compiler loops recorded 27
completions. Station retained 22,391 cycles, 11,092 pairs and 13,004
rail publications. All passive commands were zero. The recorder lost
no cycles and verification passed on Station and the Mac using the
recording revision. Raw history retained 2,706 observations across
11,010 publication sequence numbers. Live retained 2,513 across 11,005.
The raw history worker uses depth eight and a registered 108-row strip
on occlusion. Its 2.46 Hz delivery remains inadequate. The matching
CameraInfo channel saw 10,889 stamps. A sequence gap counts publications
absent from the record. It cannot locate a loss at DDS, callback,
validation or IPC without a matching observation at each boundary.
The raw history callback numbers ran from 1 through 2,706 without
a gap. The two live workers also had no internal callback gaps.
No recorded callback in these runs produced a missing position.

An independent H.264 reader used the already published keyframes, original
header stamps, matching CameraInfo and the same strip detector. Refuse
a dependent, delayed, corrupt or mismatched picture. It retained 4,029
located poses across 4,056 sequence numbers over 551.69 s. In the common
546.76 s of recorded exposure time, 876 stamps matched the 1,150 live
observations. H.264 supplied 3,113 additional stamps. Of 5,361 raw
CameraInfo stamps, 1,159 appeared in neither image stream. The 52
different same-stamp estimates differed by at most 0.371 mm on a stationary
panel. The plant uses exact positions for sampled frames, so these
differences and actual detection failures are absent from its results.

The comparison below uses 20 evenly spaced sample offsets, 20 random
rotations with shuffled contiguous 10 s bursts and the same 20 schedules
with independent ±4% period changes each lap. Seeds 0–19, pace seeds
80000–80019. Preserve source spacings and observed ages together. The
joint test rotates both streams on a common clock. It repeats after the
common span. A and B combine original live delivery with the separate
H.264 recording, a counterfactual. The long raw comparison also includes
a continuous first 1,100 s before wrapping. Times are median / nearest-rank
p95 / worst **finished** seconds. Report every hold and two-hour timeout
separately. The fixed 20 Hz plant does not simulate OS scheduling.

| Delivery and policy | Finished s | Failed / 60 | Within 1,083.75 s |
|---|---|---:|---:|
|A, original|4,077 / 6,182 / 7,008|0|0|
|B, original|3,322 / 4,652 / 5,255|1|0|
|Joint live, original|4,711 / 6,475 / 6,993|4|0|
|Long raw live, original|3,779 / 5,878 / 6,542|0|0|
|Long raw with extra raw subscriber|1,427 / 1,427 / 1,427|59|0|
|A, B or joint live alone, new scorer|No completions|60 each|0|
|A with H.264, original approach|867 / 879 / 907|0|60|
|B with H.264, original approach|867 / 887 / 920|0|60|
|Joint with H.264, original approach|868 / 927 / 940|0|60|
|A with H.264, later downshift|824 / 837 / 865|0|60|
|B with H.264, later downshift|824 / 845 / 878|0|60|
|Joint with H.264, later downshift|826 / 884 / 898|0|60|
|Joint, hypothetical 42 at 32 mm/s|773 / 838 / 911|0|60|
|Joint, 46 at 105 mm/s throughout approach|792 / 792 / 792|59|1|

For 42 the A/B medians were 771/772 s, p95 778/788 and maxima 812/825,
all finished. At 46 the A/B medians were 826/837 s and p95 and maxima
840/840 with 55/53 failures. Many approaches never provided a safe
brake window. Keep these alternatives experimental.

On the original traces alone, the revised study held at 713.30 s
in A with eight measured laps and 525.30 s in B with three. Both
needed an approach. The fixed normal and constant two-second schedules
parked at 846.50 and 827.25 s. The missed dock blackout took 1,230.75 s,
outside target. The forced feedback and scheduler faults cost two
interruptions and finished at 982.70 s. All four completed with 16
measured laps and no invalid scores.

Periodicity matters, particularly in the tail. Original A's median
fell from 4,254 s at fixed offsets to 3,527 with shuffled bursts, then
4,079 with pace variation. B gave 3,336 / 3,332 / 3,222. Alignment
cannot explain all the runs still incomplete after two simulated hours. In the joint comparison
the live-only baseline matched 4,168 of 10,241 true returns, versus
1,451/1,462 with historical delivery and later downshift. No extra
crossings were recorded. Maximum absolute timestamp errors were
12.91 and 7.64 ms. No avoidable traction interruption occurred in
these two fixed-clock sets. A diagnostic hold is a failed study.

| Fixed alignment | A before / after | B before / after |
|---|---:|---:|
|Total s|4,883.10 / 824.55|3,539.80 / 824.20|
|Required travel through scoring, s|690.79 / 689.50|690.29 / 689.25|
|Extra pre-park circulation, s|3,197.76 / 0|2,668.96 / 0|
|Valid laps / excluded intervals before|25 / 33|26 / 25|
|Valid laps / excluded intervals after|16 / 0|16 / 0|
|Passes detected before → after|67/131 → 24/24|59/133 → 24/24|
|Maximum crossing error ms|8.37 / 1.64|10.18 / 2.27|
|First pair decision s|244.30 / 127.75|283.85 / 126.95|
|59 s, including acquisition|244.35 / 127.80|283.90 / 127.00|
|64 s|196.65 / 98.45|261.15 / 98.85|
|68 s|899.80 / 80.55|556.30 / 80.50|
|72 s|135.00 / 68.15|783.75 / 68.20|
|75 s|201.70 / 61.10|584.50 / 61.20|
|72 separation s|424.65 / 66.35|66.60 / 66.25|
|75 repeat s|302.65 / 61.05|423.45 / 61.10|
|55 reference s|1,485.15 / 127.45|400.65 / 127.20|
|Parking including verification s|993.15 / 133.65|179.50 / 133.90|
|Signed parking error mm|−6.65 / +0.61|+0.55 / +0.60|

### Sensitivity to the measured field of view

The ±120 mm plant is optimistic. Some recorded returns became clear
near −25 mm. Masking the departure there caused **60/60 failures**
in both original and revised joint trials at print center. A second
fixed plane at +40 mm centers the 130 mm between a supported +105 mm
entry and −25 mm exit. Score all three crossings at this same plane.
Never combine marks or change the braking goal. The offline default stays
at center. The staged scorer now fixes +40 using the held-out comparison
above.

Reusing center calibration here gave a 65.94 ms outlier. Exclude
the unresolved entry plateau beyond +105 mm. Fit equivalent curvature
at +40 mm separately, 115.3 mm/s² on the fit clips and 116.8 on the
holdout. A 120 mm/s² allowance recovered 12/12 dense and delayed
crossings with a maximum 1.42 ms difference. One-in-eight, irregular
and noisy subsampling recovered 83, 192 and 192 of 240 respectively,
with worst errors 34.62, 32.57 and 39.72 ms. No false return was
recorded. On masked joint delivery the revised plane completed 42/60,
median 926 s, p95 1,054 s, worst 1,168 s. Only 40/60 met target.
A completed 44/60 with 865.50 / 996.50 / 1,001.25 s. B completed
45/60 with 897.90 / 1,007.85 / 1,052.95 s. All other runs in A
and B held. Visibility and sampling need to be qualified together.

### One shared Station reader

Use one H.264 subscription for both consumers. Deliver the newest pose
in each batch to live control and the others to the passage ledger.
The ledger also sees live poses. Process a grid first, then rectify
only the 108-row strip when covered. Decoding still materializes an RGB
frame. Keep no image queue in the controller. Two nonblocking datagram
sockets isolate camera load from electrical feedback, drained first,
with a combined limit of 32 rows per cycle. Recording has its own socket
and process. The control tick still performs bounded ordered bookkeeping
before dispatch. Include that cost when measuring the deadline.

A separate 185 s Station run with two compiler loops (six completions
each) and per-row recorder sync retained 2,103 located stationary poses
over 175.50 s, about 12 Hz. The longest exposure gap was 267 ms.
Of 2,172 publisher sequence numbers, 69 were absent. Callback
numbers 1–2,103 all survived. Of 2,101 CameraInfo stamps in range,
25 had no matching image in the log. Another 27 images lacked a
same-stamp CameraInfo. The reader checks the latest calibration and
each packet's decoded stamp. Thirty cycles had two images, retaining
30 older poses that newest-only processing would have lost. No view
exceeded 1.074 s in age. We cannot distinguish upstream capture loss
from a publication that never reached an image callback.

Both machines replayed all 3,700 cycles. No recorder loss, nonzero
passive proposal or worker error occurred. Worst simulated renewal
gap was 70.85 ms, worst time through dispatch 30.06 ms. The shadow
command used 132.26 user and 14.68 system CPU seconds over 195.68 s,
peak RSS 279,716 KiB. Removing the duplicate raw reader also removed
its artificial sleeps and restart. The timing difference from the
long trial cannot be attributed to the codec alone.

Replay the same 60 offset, burst and pace schedules on that one stream.
This repeats a shorter trace under real compilation. It does not test
a continuous moving consist. With ±120 mm visible the original center
policy and revised center policy both finished 60/60 on time, taking
867.88 / 880.05 / 882.00 and 824.30 / 836.25 / 838.65 s respectively.
With the same −25 mm departure mask the results change substantially.

| Shared delivery, narrow view | Median / p95 / worst finished s | Failed / 60 | Within target |
|---|---|---:|---:|
|Original, newest only at center|1,128.22 / 1,529.65 / 1,985.35|0|24|
|Revised, center, later downshift|929.77 / 1,054.75 / 1,060.60|30|30|
|+40 mm, original approach|868.98 / 881.65 / 913.95|0|60|
|**+40 mm, later downshift to 38**|**826.55 / 839.15 / 871.15**|**0**|**60**|
|+40 mm, hypothetical 42|772.42 / 779.45 / 817.30|0|60|
|+40 mm, hypothetical 46|783.65 / 837.40 / 837.40|51|9|

The original and highlighted cases matched 1,805/2,235 and 1,441/1,443
true passages. Neither produced a false match or a traction interruption.
Maximum simulated timestamp error fell from 1.459 to 0.679 ms and
maximum absolute parking error from 1.384 to 1.328 mm. Median Mac CPU
seconds and peak worker MiB were 0.461 and 27.08 versus 0.416 and
27.27. The model supplies exact rear coordinates. Actual compression,
location error and loss during a moving return remain unqualified.

At the unshifted alignment the original took 1,070.40 s, including
204.77 s lost to missing departure evidence and broken chains. Both
excluded intervals spanned missing returns. The revised run took
826.05 s with no such losses. Both measured 16 laps. First pair times
were 124.55 and 126.25 s. Parking took 178.05 and 136.25 s with signed
errors +0.590 and +0.848 mm. Revised stage durations from 59 through
the descending reference were 126.30, 98.85, 80.55, 68.15, 61.10,
66.35, 61.05 and 127.45 s. Keep the offset an explicit experimental
parameter. No powered selection follows from this comparison.

### Command path and restart

The long Station run used 622 CPU seconds and 262,192 KiB peak RSS
for the shadow command. The independent H.264 probe used 178 CPU
seconds and 279,488 KiB peak RSS in 562 s. Process accounting reports peak RSS
separately for each command. On the Mac the original
and revised joint trials used median 1.137 and 0.335 CPU seconds per
experiment and peak worker RSS 30.0 and 30.8 MiB. Original A/B took
0.903/0.737 CPU seconds and 26.2 MiB, revised 0.336/0.337 and 30.8 MiB.
Simulated duration differs widely. These do not establish a per-tick
speedup.

**One real timing failure in the disconnected plant.** The long observation
run reached 223.946 ms between synthetic renewals. Cycle 12,928 took
170.243 ms through simulated dispatch and emitted zero instead of 55
once. The cycle contained two rail rows and a pair, no camera callback.
Wall time less thread CPU peaked at 154.236 ms. That includes preemption
and waiting. No causal diagnosis follows. Count this as a missed deadline
even though the trace replayed exactly and the gap stayed under 250 ms.
The earlier maxima were 65.33/70.64 ms in A/B. All live proposals
and observed rail publications stayed at zero.

The private Station test in `loop.py` used an isolated ROS domain, randomly named
namespace, actual StationInput, StationManager, MotorAdapter, Fast DDS,
bridge handlers, command gate, MotorWindow, Telemetrix asyncio dispatch,
serial framing and a newly allocated pseudo-terminal. It bypassed
hardware discovery, pin setup and connection restoration. Simulated
feedback drove the writer. Of 311 PWM frames, 296 decoded to 59 and
15 to zero. All matched. DDS source to callback median/p95/max was
6.39/14.85/52.02 ms, through terminal receipt 17.27/35.64/77.84 ms.
The longest consecutive active receipt gap was 155.93 ms. Neutral then
deliberate synthetic input took ownership. A separate B test latched
and released the study. Both ended at zero. No application messages
were sent to the deployed conductor or bridge.

The rebuilt 14,298-byte Uno application matches the December isolated
readback SHA-256, 87077263204f7606c8ada595b0149b0d6f664dfbd487e5a6ba073d9a8e419ca1.
The standard simavr suite passed, including partial-frame expiry with
last rise 249.8682 ms from frame start. A separate instrumented replay
fed the terminal bytes into that virtual Uno. A period of 16,384 cycles
and 3,840 cycles high decodes to 59 via 256 × high / period − 1.
Single pulses are unreliable. The replay included short pulses near
renewals as well as 22,773 complete 59 cycles. The raw edge log is `pins.csv`.
The origin of those short pulses is unresolved. No current physical pin capture exists.

For diagnostics requiring the exact count, capture D4 and D5 on
an independent, timestamped instrument. Calibrate against known stable
bins, including true continuous low. Preserve the entire waveform,
transition pulses, polarity, sample gaps, reset transients and clock
alignment with serial traffic and loaded rail response. Require stable
cycles, fresh agreement and an explicit unknown on gaps or conflicts.
Do not fill Rail.count from a request, pseudo-terminal or filtered
voltage. The [Uno reset circuit](https://store.arduino.cc/products/arduino-uno-rev3)
makes a new serial connection a reset risk. The
[driver](https://www.pololu.com/product/755) lacks general thermal and
overcurrent protection. No safe current-duration curve follows from
the archived RMS observations.

The Linux serial ownership test used an absent temporary path and
an alias. It passed on Station with the same test and implementation
hashes as on the Mac. The active bridge retained sole ownership of
the real Uno, PID 1928829. The split drivers, camera, bridge and control
remained active on 87c5e03b. Bridge and control stayed disabled at boot.

Station independently sealed two 32 s passive segments across process
exit and restart. Both hosts verified 639 and 640 cycles, zero passive
outputs and a matching previous-segment digest. The recorder flushes
the trace, SHA-256 summary and directory. A damaged predecessor blocks
continuation. Only closed evidence survives. No active ownership,
demand or power permission is restored. This checks a clean passive
restart. Crash recovery under powered travel, USB-to-pin timing,
deployed watchdog and physical pad handoff still require the isolated
fixture. SSH detached, but the Mac remained on the network.

See the [commissioning audit](motor01-commissioning.md#qualification-by-operation)
for the revised hardware requirements. No physical 59/64/68, faster
repeat, descending 55 or park was attempted here.

### Audit files and paired replay

On the Mac the retained run is in `~/.local/state/oasis/train-progress`.
`original-{A,B}-passages.json` preserve the actual simulated return,
setting, decision, charge and nearby samples as triples of seconds
relative to the return, position in mm and delivery age in seconds.
B's single “no correspondence” row is the 800 ms rounding case above.
See `parking-{A,B,Z}.csv` for the tick-by-tick approaches from `dock.py`.
`original.jsonl` includes the zero-delay accounting reference.
`before.jsonl`, `*-final.jsonl`, `adjusted.jsonl`, `single-*.jsonl` and `shared-*.jsonl`
contain the trial results. The original source schedules are in the
sibling `train-delay` directory. `closed/long.jsonl` is the complete raw
recording. `long.jsonl` is its prefix for the overlap with `codec.jsonl`.
`shared.jsonl` is the independent single-reader run. Use the recording
revision for exact shadow verification of old traces.

In the prepared OASIS root environment below, regenerate into a fresh
sibling directory. The local audit scripts use the same plant and
delivery code as their respective checkouts. A and B need the original
schedules, J needs the two simultaneous streams and S needs only the
single stream. Use `FULL=1` with R for the paired long raw run,
L for live alone. The R comparison uses the `original` and `raw` policies.

```bash
(
set -e
a="$HOME/.local/state/oasis/train-progress"
b="$HOME/.local/state/oasis/train-progress-replay-$(date +%s)"
mkdir "$b"
cp "$a"/{bench,table}.py "$b/"
ln -s "$a"/{long.jsonl,codec.jsonl,shared.jsonl,closed} "$b/"
s=$(mktemp -d)
trap 'rm -rf "$s"' EXIT
git archive 8d2e38e7 oasis_control/oasis_control | tar -x -C "$s"
modes=exact,offset,blocks,pace
PYTHONPATH="$s/oasis_control:$PYTHONPATH" python "$b/bench.py" original Z exact > "$b/zero.jsonl"
PYTHONPATH="$s/oasis_control:$PYTHONPATH" python "$b/bench.py" original ABJ "$modes" > "$b/baseline.jsonl"
python "$b/bench.py" profile ABJ "$modes" > "$b/profile.jsonl"
CROP=25 PYTHONPATH="$s/oasis_control:$PYTHONPATH" python "$b/bench.py" original S "$modes" > "$b/old.jsonl"
LINE=40 CROP=25 python "$b/bench.py" profile S "$modes" > "$b/new.jsonl"
python "$b/table.py" "$b"/{baseline,profile,old,new}.jsonl
python "$a/paired-replay.py"
LINE=40 python "$a/paired-replay.py"
)
```

`native.py` produced the JPEG measurements. `sparse.py`, `coverage.py`
and `fit40.py` summarize candidate brackets. The paired replay keeps
the same dropped frames and ages when adding noise. For a single
in-tree replay use `trial("shared", trace(path, "shared"), plane=Plane(40, 105, 120), departure_mm=25)`
from `oasis_control.train.delays` with a Path and the Plane class.

In the staged Station environment below with the ROS FFmpeg packet
messages and isolated PyAV 19.1 available, substitute the following
for the stress run and extend the compiler loops through the test.
Use fresh paths. The seal writes the JSON sidecar itself. For a
separate history reader alongside raw live input use `--history raw`
or `--history h264`.

```bash
python3 -m oasis_control.nodes.train_shadow shared.jsonl cal --seconds 185 --stress --history shared --seal
python3 -m oasis_control.nodes.train_shadow shared.jsonl --verify
python3 -m oasis_control.nodes.train_shadow next.jsonl cal --seconds 32 --history shared --previous shared.jsonl --seal
python3 -m oasis_control.nodes.train_shadow next.jsonl --verify
```

## Reproduce

From the OASIS root in the prepared Mac environment, inside the fleet
command wrapper, use Python directly. No ROS rebuild or service install
is needed. Use a new artifact directory for each run.

```bash
export PATH="$PWD/.tox/py315/bin:$PATH"
export PYTHONPATH="$PWD/ros-ws/cv/install/python/cv2/python-3.15":oasis_control:oasis_drivers_py:oasis_perception_py
python -m compileall -q oasis_control/oasis_control/{train,nodes/train_shadow.py}
black --check oasis_control && isort --check-only oasis_control
flake8 oasis_control && mypy oasis_control
pytest -q --rootdir=oasis_control oasis_control/test
pytest -q --rootdir=oasis_drivers_py oasis_drivers_py/test
a="$HOME/.local/state/oasis/train-shadow/$(date +%s)"
mkdir -p "$a"
python -m oasis_control.train.simulate --log "$a/clean.jsonl"
python -m oasis_control.train.simulate --faults --log "$a/faults.jsonl"
python -m oasis_control.train.simulate --until 100 --log "$a/resume.jsonl"
python -m oasis_control.train.simulate --resume 2 --log "$a/resume.jsonl"
d="$HOME/Datasets/Train"
python -m oasis_control.train.history "$d" \
  "$d"/studies/train-phase2e5/{l09,l22,l23,l29,l37,l43,l46,l47,l48,l65,l67,l82,l97,r46,r47,r106}/data/sessions/* \
  "$d"/sessions/*{b8a6b7fd,0d3a7da3}*
e="$d/studies/train-phase2e5"
python -m oasis_control.train.approaches "$e"/{l37,l43,l46}/data/sessions/* --save "$a/fit.json"
python -m oasis_control.train.approaches "$e"/{l47,l48,l65,l67}/data/sessions/* --save "$a/test.json"
python -m oasis_control.train.delays > "$a/cases.jsonl"
```

A simulation journal records inputs, decisions and plant state per tick.
Resume replays from the beginning and adds explicit virtual downtime.
The deployment record separates real idle restarts from synthetic drive.
The [firmware simulator](../oasis_mcu/test/README.md) is a separate build.

For a detached passive repeat from the Mac use a fresh run directory.
This stages a source snapshot outside the deployed checkout. The two
compiler loops are test load. They can be omitted for observation only.
The system NumPy path matches Station's OpenCV ABI. Both shells run
under the fleet command wrapper.

```bash
(
set -e
d="$HOME/Datasets/Train/studies"
s=$(mktemp -d)
trap 'rm -rf "$s"' EXIT
mkdir -p "$s"/{oasis_control/nodes,oasis_perception,cal}
cp -R oasis_control/oasis_control/{train,measurement,__init__.py} "$s/oasis_control/"
cp oasis_control/oasis_control/nodes/{train_shadow,__init__}.py "$s/oasis_control/nodes/"
cp -R oasis_perception_py/oasis_perception/{motion,__init__.py} "$s/oasis_perception/"
cp "$d/train-phase2e5/caml120/"{intrinsics,registration}.json "$s/cal/"
cp "$d/train-phase2e5/current25.jpg" "$s/cal/full.jpg"
cp "$d/train-missions/vision/anchor.jpg" "$s/cal/tilted.jpg"
rsync -a --rsync-path='.local/bin/oasis-agent-run --emoji 🚉 --label TrainShadow rsync' --exclude=__pycache__ "$s/" oasis-station:.local/state/oasis/train-delay-repeat/
)
run=$(cat <<'END'
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_DEFAULT_PROFILES_FILE=/etc/oasis/fastdds-registration-only.xml ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source ~/Documents/oasis/ros-ws/oasis-lyrical/install/setup.bash
export PYTHONPATH="/usr/lib/python3/dist-packages:$PYTHONPATH"
cd ~/.local/state/oasis/train-delay-repeat || exit 1
export PYTHONPATH="$PWD:$PYTHONPATH" PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR="$PWD/roslog"
python3 -m oasis_control.nodes.train_shadow base.jsonl cal --seconds 60 > base.json &&
python3 -m oasis_control.nodes.train_shadow base.jsonl --verify > base.txt
scratch=$(mktemp -d) || exit 1
echo "#include <regex>" > "$scratch/load.cpp"
echo "bool match(std::string s){return std::regex_match(s,std::regex(\"[0-9]+\"));}" >> "$scratch/load.cpp"
until_s=$((SECONDS+92))
for k in 1 2
do
 (while ((SECONDS<until_s)); do c++ -O2 -c "$scratch/load.cpp" -o "$scratch/$k.o" || break; echo "$SECONDS"; done) > "build-$k.log" 2>&1 &
done
python3 -m oasis_control.nodes.train_shadow stress.jsonl cal --seconds 105 --stress > stress.json &&
python3 -m oasis_control.nodes.train_shadow stress.jsonl --verify > verified.txt
wait
rm -rf "$scratch"
END
)
ssh oasis-station "~/.local/bin/oasis-agent-run --emoji 🚉 --label TrainShadow --detach station-delay bash -c '$run'"
```

After both detached summaries and verified counts appear, fetch the
closed traces. Run in the same prepared Mac environment.

```bash
rsync -a --rsync-path='.local/bin/oasis-agent-run --emoji 🚉 --label TrainShadow rsync' --include='*.json*' --include='*.log' --include='*.txt' --exclude='*' oasis-station:.local/state/oasis/train-delay-repeat/ "$a/"
for k in base stress; do
  python -m oasis_control.nodes.train_shadow "$a/$k.jsonl" --verify
done
python -m oasis_control.train.delays "$a"/{base,stress}.jsonl
```
