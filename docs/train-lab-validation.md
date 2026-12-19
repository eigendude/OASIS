# Station measurement validation, 18 December 2026

See [the operating contract](train-control.md), [commissioning evidence](motor01-commissioning.md)
and [the pre-consolidation record](train-validation.md). The earlier Mac evidence
directory is `~/.local/state/oasis/train-consolidation`. Station's logs,
source archives and isolated terminal traces remain under
`~/.local/state/oasis/motor01-commission/{lab,lab17,lab18,stage}`.

## v26 pair admission and Station verification

At `fa0badb8` the supplied parser test accepted all four impossible
durations (10, 60, 70 and 70.5 s). The 60 s single rejection and 240 s
pair controls passed. The same file now passes unmodified. With its
35–45 s synthetic bounds, the completion estimate from dispatch is
214.408 s and the normal load plan is 82.740 A²s before allowing elapsed
acquisition. These numbers belong only to the fixture. Permanent tests
also cover elapsed time, feeder cost, no powered retries, a confirmed
unused reservation, optional audio loss, the timed supervised check,
unavailable feedback and repeated gaps. Plain tox without a developer
import path passed 810 tests with two skips. The earlier archive test
now imports the local perception package in the control test environment.

### Physical observations and running software

The [manual input record](motor01-commissioning.md#live-admission-on-18-december)
was captured during `lab26/long` on v25. Under two C++ compilers (86
compilations), synchronized writes, shared camera and 48 kHz audio, the
348.28 s trace had 6,829 decisions with no stale electrical snapshots
or trace gaps. Worst tick, drain, pair age, rail age and camera delay
were 152.51, 57.66, 179.25, 217.90 and 1,797.83 ms. Maximum pair scan
to last publication was 115.36 ms. Independent maxima for DDS delivery,
queue wait and callback work were 86.40, 101.13 and 10.25 ms.

Station installed `3133b769` (control tree `f39e52be3d83`, 413 manifest
entries) at zero with B latched. Checked the active executable, package
trees, overrides, overlays, service weights, endpoints, same-scan ADC,
paired meters and advancing camera. Telemetry v22 retained CPUWeight 800,
camera v13 and bridge v12 stayed running. Bridge PID 2004336 remained
the sole communicator with PID 1 retaining tty inode 2162. Control was
unavailable for 20.46 s from unit stopping to manager initialization.
No reset, new exposure debit or motion request. All nine previews were
ineligible. The live endpoint was connected. The latched stop precludes
authority independently of missing conditions and limits.

The second recording (`lab26/retained`, v26) spans 228.24 s with 74
compilations. All 4,509 decisions saw B latched, zero demand, zero
differential and fresh electrical snapshots. No trace gaps. Polling
advanced 765 feeder and 991 rail snapshots, including one feeder pair
where the prior value would have expired. The maximum pair and rail
ages were 190.30 and 167.13 ms. Tick, drain and camera delay peaked
at 144.22, 57.91 and 1,458.57 ms. Pair scan to publication reached
67.35 ms. Individual feeder DDS delivery, callback wait and work peaked
at 53.16, 103.25 and 7.97 ms. These maxima occurred independently.
No new pad input, unlatched operation or motor thermal limit is inferred.
The final lap and pair previews remained blocked.

### Isolated tests and synthetic travel

A private loopback DDS and serial fixture exercised lost configuration
reply, writer loss and restart, recorder termination, stop, takeover,
missing ADC, B persistence and rejected reacquisition. All 95 positive
frames matched among 834 PWM frames. Worst decision spacing within
active bursts was 94.44 ms. Dispatch reached 24.72 ms, decision to test
terminal 74.03 ms, consecutive positive frames 122.54 ms. A 23.853 s
gap from the killed writer's final positive frame to zero on restoration
is downtime. This test cannot measure installed pin decay.

On the original v24 clock (seed 1, offset 3000), two fresh decisions
straddled a 265.2 ms ADC gap while slowing. Previously the second score
survived but the controller held at 166.475 s. A timely compatible
response that loses its continuity window now gets at most one extra
settling interval to re-establish strict evidence. A new gap cannot
extend the absolute deadline. No scoring, escalation or 250 ms live
freshness exemption. The same replay parked at 181.780 s with both
scores and no extra circuit. On `lab26/long` offsets 0 and 1430 the
synthetic pairs agreed with closed scoring, parked at 183.140 and
182.522 s and took 15.072 and 15.641 s to approach. The single parked
at 62.072 s with 18.637 s approach. On the new v26 clock, seed 0 from
offset zero completed a simulated pair in 185.059 s and a single in
60.531 s with approaches of 14.985 and 17.788 s. All finished at simulated
zero with a feasible next departure and no added circulation. Physical
crawl and braking remain unknown.

Raw evidence is on Station in `motor01-commission/lab26` and
`stage/probe26r`. The Mac keeps `~/.local/state/oasis/train-pair`,
including `final-replay.log`, native audio and the updated property sheet.
The historical results below describe earlier windows.

## Installed controller and feedback path, v23–25

These are **passive Station measurements** and **isolated tests**.
There was no positive command to the installed motor. The Mac keeps
`~/.local/state/oasis/train-feeders` and Station retains `lab23` through
`lab25` under the directory above. See the [installation record](station-traction.md)
and [physical gate](motor01-commissioning.md#three-levels-of-qualification).

### Acquisition to decision

The two ACS37800s report windowed measurements. The installed configuration
logs N=1023, 31.9687 ms RMS, filter length 3. A shared host stamp marks
the start of a nominal 10 Hz scan before sequential I²C reads. Equal stamps
pair these reads. Neither their relative conversion phase nor the first
instant of a physical transient is observable from DDS. Likewise the
bridge stamps ADC reports, not individual Uno conversions.

At +18.151 s in the original v22 recording the owner's prior pair was
about 267 ms old following a 136 ms timer interval. Two newer pairs were
published approximately 148 and 24 ms before the decision. A separate
reader handled them about 116 and 12 ms before it. Neither reader receipt
nor work scheduling in the owner was logged then. Its first three misses
at +12.253 to +12.442 predate independent coverage. No log can apportion
these specific misses exactly between delayed delivery, queued callbacks
and scheduling. A fresh v22 baseline also saw one stale ADC decision
near +73.721 s, including about 76 ms runnable wait.

The executor can select the timer ahead of a ready subscription. v23
drains the same meter readers before snapshot selection. v24 adds the
ADC reader. Each drain is bounded by queue depth. There is no extra
subscriber in the production control path. Retain intermediate scans,
alarms and equal-stamp pairs even if a newer observation wins the live
snapshot. Reject stale data at dispatch. See the [timing fields](train-control.md#live-path),
[owner](../oasis_control/oasis_control/nodes/motor01.py) and
[reader](../oasis_control/oasis_control/lego_models/station_manager.py).
v25 also invalidates clipped A0 and separates operation-specific evidence.

Times in ms. Peak age includes age of last known data on misses. Missing
means no admissible sample at that decision. Windows differ in length and
image content. No deadline changed.

| Trace | Decisions | Pair p50 / p95 / p99 / max | Missing pair / rail | Rail max | C++ builds |
|---|---:|---|---:|---:|---:|
| v22 original | 2335 | 104 / 140 / 185 / 563 | 4 / 0 | 224 | 36 |
| v22 baseline | 3230 | 110 / 141 / 183 / 232 | 0 / 1 | 306 | 50 |
| v23 drained | 5066 | 71 / 118 / 125 / 170 | 0 / 1 | 267 | 86 |
| v24 combined | 7339 | 74 / 116 / 125 / 169 | 0 / 0 | 217 | 112 |
| v25 repeat | 3235 | 63 / 119 / 130 / 176 | 0 / 0 | 198 | 50 |

Two concurrent C++17 compilers, 4 MiB synchronized writes per round,
live shared camera, manual reports, native audio and session recording
continued. During the combined Ethernet sample, receive and transmit
counters advanced 276 and 448 MB. Most combined frames were clear.
The v25 run had a visible rear. Its 1,495 processed observations reached
1.421 s source-to-processing delay. The longest control interval was
118.7 ms (combined 167.9). Reader polling took median 2.21 ms, peak
43.35 ms wall time. Timer CPU peaked at 17.00 ms. The conductor main
thread accumulated 61.55 s runnable wait across the repeat. Those
measurements separate starvation from CPU work but cannot uniquely assign
a pause to the GIL, storage or GC. They support keeping the service weight
and draining existing queues before adding more executors.

Of 1,633 v25 pairs, the longest scan-to-publication time was 77.69 ms.
Individual DDS, reader wait and callback maxima were 61.10, 95.64 and
7.56 ms. Pair completion skew reached 106.54 ms. Source to complete pair
peaked at 135.63 ms. Last publication to first actual use peaked at
88.63 ms among matched selected pairs. These are different populations.
Never sum independent maxima. Polling selected newer data on 1,440
feeder and 699 ADC decisions. In v24 it advanced 1,051 and 1,500, once
on each channel where the pre-drain sample would have expired. v24/v25
pair margins were 81.0/74.4 ms, rail margins 33.5/52.3 ms. Two clean
runs cannot guarantee future timeliness. See `report/latency.csv`,
`expiry.csv`, `lab23/*/trace.jsonl` and `meter.json`.

### Private command path and deployment

The installed packages were exercised with isolated DDS, loopback and
a pseudo-terminal. Recorder death, suppressed configuration replies,
fresh startup, manual takeover, missing feedback, writer death and a
surviving B latch were exercised without the real motor. A v23 trial
failed during recorder loss with synthetic feeder expiry. Retain the
failure and the successful instrumented rerun. v24 matched 92 positive
frames of 888 and v25 matched 99 of 923. In the latter, maximum decision
to dispatch was 21.32 ms, dispatch to PTY 81.34 ms, decision to PTY
87.59 ms and positive-to-positive interval 105.70 ms within bursts.
The 23.49 s from writer death to a new zero is an outage. Real watchdog
decay needs independent measurement. None of 230 instrumented conductor
collections overlapped a positive decision-to-dispatch interval.

An extra v24 controller, instrumented bridge and serial fixture competing
with the live stack, filming and other work produced **256 positive
publications, 256 bridge callbacks, 255 PTY frames**. At the 266.57 ms
frame gap the decision interval was 191.83 ms. One callback arrived
57.39 ms after publication. No conductor collection overlapped it. The
next PTY observation fits the following command. Missing serial write
timestamps prevent distinguishing deadline rejection from service delay
precisely. The fixture logged expiry. Its shell returned success despite
the mismatch. Check frame equality explicitly. Concurrent service health
also rejected a 668 ms old image. The subsequent full check passed.
Keep this overload result separate from nominal recipient timing.

In v25 the private repeat inside system.slice also lost one of 256
positive messages after the bridge callback, maximum PTY gap 235.75 ms.
Compiling finished near the start of its drive window. Triggering the
load after startup produced 24 positive callbacks and 20 PTY frames,
two fixture expiries and holds on response and scheduling. These were
real timing failures in the duplicate stack. No deadline was relaxed.

A separate top-level lab slice kept this extra stack out of the system
services' shared CPU allocation. The production conductor already has
its own top-level slice. With two compilers and synchronized writes
started at preview, all six private checks ended by intentional local
stop. All 248 positive decisions matched callbacks, queue submissions,
writes and PTY frames. Maximum dispatch was 32.27 ms, publication to
callback 51.65, callback to queue 19.52, queue to write start 37.00,
decision to observed PTY frame 81.00, within-burst PTY interval 183.29.
A PTY peer can run before the writer records syscall return. Compare
timestamp boundaries separately. The seventh check correctly refused
12 more suspect seconds after reserving 72 of 80. The shell expected
another start and exited nonzero. See `lab25/active/check7.json`,
`report/active-write.csv` and `report/v25-active-timing.csv`. This
bench isolates scheduling contention. It does not verify the real Uno
under drive. The active service definitions did not acquire a lab slice.

The three warm transactions replaced only the conductor. v25 installed
control tree `71e1def72479`, matching the consolidated series. Its release
manifest digest starts `8967f43b1ebb`. Active driver boundaries remained
camera v13, bridge v12, telemetry v22 at CPUWeight 800. Effective unit
overrides, executable, prefix, installed packages, manifests, retained
descriptor inode 2162 and sole reader PID 2004336 were checked. PID 1
retains the passive reference. Both command endpoints were unique.
See `lab25/{final,switch,recovery}.log`. The management checkout remained
at `b99e2a14`. Batch analysis of the v25 film, repeat and v24 combined
sessions on both hosts matched source hashes, commands, electrical data
and zero crossings. Maximum numerical difference in audio was below
2 × 10⁻¹³. All nine previews remained ineligible. No automatic restart
or physical permission follows from replacement.

### Synthetic qualification and parking cost

Before and after, the supplied 144-case regression reproduced the
original CSV byte for byte. Missing acquisitions at a 250 ms age still
stop all nine single laps at each tested point. Eight early pairs fail.
Four missing 50 ms samples can leave a live age of 200 ms yet a 250 ms
gap between bracketing samples. All nine pairs interrupted at 45 s then
need another lap (median +39.9 s). Filling that gap without evidence
would grant invalid credit. In the expanded 1,044-case sweep, 207/207
reordered pair cases parked with no extra circuit. With those samples
genuinely absent, 45/207 used 63 extra circuits costing 2,507.45 s.
At 250 ms, 127/207 pair cases parked, including 118 after a stop. The
other 80 ended on exposure or feedback. Online and closed pair counts
agreed. See `faults.csv` for phase, chainage, effort, exposure and cost.
Some injections fall outside the powered window.

[Recorded replay](../oasis_control/oasis_control/train/delays.py) samples
synthetic motion and voltage at the recorded source times, retaining
arrival order, gaps and decision timing. It never loops a short recording.
The v22 trace stopped both objectives at 12.253 s for all nine plants.
Adding the independent reader as a counterfactual removes the subsequent
18.151 s pair stop. The recording ends before a complete pair and park.
The v24 trace at six overlapping offsets gave 54/54 single parks, 108
matched flying intervals and 53/54 pair parks, 41.20 simulated scored
laps per hour including approach. One 265.2 ms gap between rail reports
prevented confirming a transition at 166.475 s, around 9507 mm. Both
prior scores survived. The shorter v25 trace supported nine single parks.
It ended before pair parking. In two of nine pairs the first approach
lacked a bracket. The last crossing was still pending at trace end,
giving 16 live and 18 closed intervals. No unseen passage was credited.

The old earliest-return assumption and long slow traverse produced a
121 s crawl. Test the [measured change-distance option](train-control.md#circuit-and-park)
with a per-plant earliest return from three synthetic circuits (minimum
minus 0.35 s rounded down to tenths), 95% of minimum entry speed and
112% of observed switch-to-crawl distance. These are **fixture inputs**
only. The persistent 100-request runs on nine plants used recorded v21
tick and image delay patterns and synthetic fresh electrical feedback.
900/900 parked at measured simulated zero with an admissible next plan
and independently replayed circuit. Final rears +47.75 to +51.50 mm.
Median downshift 38.94 s, crawl 19.45 s (16.50–23.49) and completion
60.00 s versus 151.27 s. No extra circuit. Timing depends on both the
profile and algorithm. Do not transfer PWM 38 or these margins to a train.

To reproduce from the retained Mac directory, use the project Python
environment with control, drivers and perception on PYTHONPATH. Run
`inputs/OASIS-v22-feeder-test.py` with the checkout argument, then
`path.py`, `faults.py`, `long.py` and `retest25.py` against the saved
inputs. `hundred.py 0` through `hundred.py 8` use `calibration.json` and
the preceding lifecycle timing files. Compare the report CSVs. Use fresh
output paths for repeat jobs. The maintained tests cover reader ordering,
alarm retention, clipping, admission, replay and approach budgeting.

## Repeatable circuit and writer recovery

The Mac keeps the inputs, scripts, traces and cost ledger in
`~/.local/state/oasis/train-lifecycle`. Station retains `lab20`, `lab21`,
`lab22` and `stage` under `~/.local/state/oasis/motor01-commission`.
The named versions describe the actual release at each measurement.

### Route evidence

The new circuit results below are simulations. In `before.log` all eight
original runs requested zero at 42.20 s. From +50 and +66.01 mm they
travelled 6654.13 and 6656.42 mm before zero, then 6667.78 and 6670.11 mm
including coast on the old 6400 mm fixture. The rear ended at −217.78
and −204.10 mm, outside the ±120 mm camera. The supplied repeatability
CSV for `b2a33f40` shows a second failure on the nominal track. All 18
start-relative sequences failed after 82 completed requests in total.
The experimental +80 mm reference completed 216 requests in that test.

All 78 supplied joints agree with the [centerline](../oasis_control/oasis_control/train/track.py)
within 0.000001 mm. At simulated cruise, a missed frame can skip the
usable +105 to +82 mm approach. Some three-circuit runs consequently
lost a bracket. The fixed +70 mm spatial reference provides more
approach room and still separates the +50 mm synthetic goal from the
crossing. It is an experimental setting for physical calibration.
An origin-relative stop accumulated error and consumed the available
parking band. The new goal stays fixed across operations.

Each sequence keeps one simulated plant, its timestamps, residual motion,
demand, filtered taps, pending images and cumulative load. A fresh
Station writer acquires each request. Independent plant values and a
closed detector check the outcome. The trajectories include synthetic
grade drag, a one-bin rail disturbance, missing every fourth image and
reordered deliveries. The sequence observes, parks after one, one and
three circuits, observes, then parks after one more. Nine parameter sets
start at +50 or +66.01 mm. Timing replay uses measured Station callback
intervals and image processing delays with synthetic live electrical
samples. A genuine expired meter still requires protective action.

| Test | Parked requests | Circuits | Rear range mm | Median one-lap request s |
|---|---:|---:|---:|---:|
| 0, 200, 500, 1500 ms plus reordered frames | 288/288 | 432 | 49.97–51.17 | 150.925 |
| Four loaded timing replays with writer recovery | 288/288 | 432 | 48.19–51.31 | 151.057 |
| 100 single laps per motor with writer recovery | 900/900 | 900 | 47.78–51.39 | 151.266 |

All rows finished with zero commanded count and geometry for the next
request. No extra winding or disputed last bracket. Over 900 single
requests speed at release was below 0.022 mm/s and voltage below
0.000019 V. Travel minus one nominal loop ranged from −2.761 to
+15.843 mm including the initial approach from +66.01 mm. Coast after
zero ranged from 1.595 to 3.112 mm. The parking maneuver deliberately
spends more time approaching than the old through run. Its synthetic
38 crawl, speeds and braking model confer no physical permission.
See `route-matrix.csv`, `route-jitter.csv`, `route-hundred*.csv` and
`verified-coordinates.log`. The historical +40 mm benchmark remains
41.847526 s at inferred 57.

### Causality and protection

In the pre-v21 timing sweep 14 of 273 jobs disagreed with replay on
crossing time. A completed exposure could expire merely because its
consumer ran later. v21 admits by processing completion time while
keeping the prior finalized watermark immutable. Electrical scoring
follows source time independently of current protection.

On `b2a33f40` restoring an endpoint at 1.00 s created a fictitious
powered attempt. The lap terminated at 1.05 s with zero travel. The
pair actually launched at 1.40 s, then exhausted retry effort at 38.80 s
with no lap. Single missing ticks at 0.30 and 0.35 s stopped the pair
at 38.15 and 38.20 s. With v22 the one-second loss launched at 1.05 s
and finished at 151.90 s for lap and 167.65 s for pair on this original
fixture. The latter earned two consecutive intervals. Neither spent
recovery effort. The pair makes another approach to park after the
third flying mark. The single-lap operation parks on its first return.

Regressions cover every startup tick through the first proposal, delayed,
duplicate and reversed zero evidence, dispatch expiry, unavailable
configuration and fresh owner startup. After genuine post-launch loss
the single start terminates without credit. A supported pair recovers
at the previous qualified effort. Actual dispatch, feedback and optical
progress are separate. An ambiguous publication preserves the reservation
and forces a new zero even with a cached zero. No experimental restart
is inferred from process startup.

The isolated v22 Station fixture used a private network, DDS domain,
shared memory and pseudo-terminal. It exercised lost configuration
replies, killed writer, failed recorder, takeover, feedback loss and
persistent B. The first replacement with all three replies suppressed
could not start. A fresh owner started idle. The durable synthetic debit
was 60 s, 5 A²s and 42.6 suspect seconds across five operations. All 89
active frames matched. Peak tick spacing, thread CPU, dispatch, decision to
terminal and adjacent active renewals were 91.337, 4.259, 29.322, 96.089
and 115.899 ms. The 24.555 s gap across deliberate owner death ends at
a zero. It measures an outage. It cannot establish physical watchdog
behavior. See `lab22/recovery.log` and `private22`.

### Station workload and release identity

Two compilers, synchronized writes, Station H.264 and native audio ran
while an independent meter subscriber tracked acquisition, publication
and receipt. A v19 baseline missed 2 of 804 pairs. During v20 the camera
watchdog fired at 16:03:19 PST. The camera restarted independently at
16:03:32 and configured H.264 at 16:03:57. Its root cause remains
unresolved. The v20 controller rolled back to v19 and then advanced
to v21. The Uno owner stayed connected.

Two short v21 jobs at weight 200 missed 3 of 1601 paired decisions.
At +20.6075 s the prior pair was 259 ms old. At +25.2131 s publication
alone took 130 ms and the newer pair missed the decision. Weight 800
missed 0 of 1601 in two short runs. In a 100 s workload within each
110 s recording, weight 800 missed 1/2331 compared with 16/2338 at 200.
Peak acquisition-to-publication latency fell from 163.09 to 46.33 ms.
The compilers completed 36 units at 800 and 34 at 200. All signed rail
readings were fresh. Maximum image delay reached 1.971 s at 800. The
250 ms feedback expiry remains unchanged. A weighted service still
can miss a deadline.

The sustained run after service replacement at 800 had 4/2335 decisions
without fresh paired feedback, 36 compilation units and no trace drops.
The independent probe began too late to diagnose the first three.
At +18.151 s it received the updated pair 116 ms before a decision
that lacked it. Publication and consumer scheduling both matter.
Peak publication was 42.834 ms from acquisition and the longest observed
publication to first use was 216.358 ms. Maximum tick interval, signed
rail age and image processing delay were 162.715, 224.262 and 1374.835 ms.
All 2335 signed samples were zero. Median idle loads were 111.49 and
55.93 mA. No camera or control restart during this run. These passive
tests support the higher weight. They cannot guarantee deadlines.

Mac and Station batch analysis agreed on the recording hashes, commands,
electrical series, all 1158 poses and zero crossings. Across 3663 audio
windows the maximum absolute numeric difference was below 1.2 × 10⁻¹³.
Maximum clock residual was 3.601 ms. See `lab22/comparison.log`,
`loaded-22.log` and `stale22.log` on the Mac.

### Release identity

| Station release | Source at build | Control tree prefix |
|---|---|---|
| v19 | `b99e2a14` | `868791031255` |
| v20 | `761121a5` | `2057909bbd6e` |
| v21 | `b2a33f40` | `9818b61817f5` |
| v22 | `20afa6da` | `f49043a34310` |

The v19 train packages match `3bea0c40`. Only Raspberry Pi setup
differs across those two source trees. The consolidated implementation
through `cc339d1b` matches v22 control, drivers (`061a888ca813`) and
Station maintenance (`d349f7733193`). Use `lab22/trees` for full IDs.
The Mac ran 583 control tests and 197 driver tests. The additional
Linux serial ownership test passed on Station.

The v22 transaction replaced telemetry then control. The outgoing v12
telemetry launcher reported a ROS adapter shutdown error on SIGINT.
The replacement started one second later. The unit and live cgroup
both reported weight 800. Control initialized in its dedicated slice.
All 413 v22 manifest entries matched. Camera v13 and bridge v12 matched
their own 407 and 405 entries. Effective overlays and unit overrides
matched. The sole conductor and bridge endpoints exchanged idle traffic.
PID 1 retained the Uno descriptor at inode 2162. The bridge remained
the only active serial owner. The control v21 and telemetry v12 fallback
manifests were checked. The earlier live rollback exercised control
from v20 to v19. All nine readiness reports list no eligible powered
operations. See `lab22/{telemetry,switch,final}.log`.

No powered experiment ran. See [equipment and pending measurements](motor01-commissioning.md).
A new v21 recording at rest preserves 48 kHz PCM, camera keys, electrical
data and command history. The annotated 12 s extract has 156 exposures,
120 zero commands, 220 zero differential readings and 120 pairs with
medians 112.40 and 55.20 mA. The indexed audio residual was at most
4.35 ms. The rear remained between +66.01 and +66.75 mm. It gives no
acceleration, applied pin, lap, isolation or autonomous parking result.

## Earlier software comparison

Baseline `70af1a96`. The local `metrics.py` counts nonblank, non-comment
Python lines, AST if statements, distinct assigned attributes of mutable
classes and distinct train module imports per file. These counts include
class definitions, diagnostics and configuration fields. They are proxies
for complexity, not the size of a running instance.

| Scope | Lines | If statements | Attributes | Imports |
|---|---:|---:|---:|---:|
| Live loop, estimator, observations, passages, electrical, study and adapter | 1424 → 1437 | 190 → 188 | 123 → 124 | 13 → 14 |
| Objectives, admission, Station socket, CLI and shadow worker | 1359 → 1757 | 135 → 190 | 32 → 52 | 15 → 22 |
| Closed replay and offline analysis added | 366 | 36 | 0 | 10 |
| Four managers and bridge configuration helper | 1006 → 952 | 75 → 71 | 84 → 84 | 1 → 1 |

Total code grew. The physical supervisor went from 32 to 28 assigned
fields. It retains the accepted feedback, response, command boundary,
timeline, stop state and charged exposures. The adapter retains writer
readiness and last dispatch. The same voltage test runs on two distinct
information sets. Electrical history no longer imports Motion or reads
live qualification. The tail retains only measurements. The two main
phase variables remain motion phase and study stage. Progress is bounded
by a milestone timer. Simple objectives add an origin, counters and
operation limits, without a second launch or recovery machine. Eight
blocking service call sites now share bounded configuration.

## Earlier simulation

The same Plant, adapter, 50 ms ticks, filtered voltage-only feedback,
+40 mm registration and thinned 15 Hz camera drive both comparisons.
`before.log`, `motion3.log` and `full.log` contain synthetic results.
Distance comes from the plant, independently of the camera detector.

| Request | Independent result |
|---|---|
| v15 check, 0 / 0.2 / 0.5 / 1.5 s delivery | 0.9914 / 0.9955 / 0.9996 / 1.0155 circuits |
| One circuit, same delays and a 1.6 s ordering window | 6654.13 mm at zero request on a 6400 mm route, all four at 42.20 s |
| Two circuits | 13050.03 mm, all four at 81.85 s |
| Return at 59 | 6356.44 to 6590.21 mm, correctly distinct from lap completion |
| Timed drive | 4.00 s from first demand at 0.35 s to zero at 4.35 s |
| Short trials, immediate delivery | 10 → 8.49 mm, 20 → 21.17 mm, 50 → 48.75 mm, 100 → 100.51 mm |
| 50 or 100 ms delay | 100 mm stopped near 93.97 mm and missed the remaining 5 mm verification band |
| 500 ms delay after 0.5 s | 50 and 100 mm stopped on expired feedback near 18.16 mm. No target credit. |

Stopped distances in the short trials include observed settling. The
test-only 0.098 s effective brake time represents the plant's discrete
coast. A 100 ms delivery test exposed a 59 → 46 → 38 parking change
during settling. Waiting for the pending setting to settle before
changing it fixed the response failure. Test cases now cover each
objective under five schedules and stop injection in reached phases.

`full.py` used seeds 752–760, gains 0.96–1.04, acceleration constants
0.35–0.67 s, braking constants 0.100–0.140 s, 1.5% random additional
camera loss and reordering up to 3.7 s. It injected 2.486 V at 122 s,
then repeated each case with one endpoint interruption at 122.1 s.
All 18 simulated studies parked in 782.45–975.45 s. The closed join
matched all 294 credited intervals. Six exclusions occurred when the
dip preceded the relevant crossing on slower plants. Nine intended
interruptions recovered in 0.65–1.55 s. Longest scoring delay was
8.111 s. No extra operator or code intervention during those studies.

The nominal v15 dip regression still changes to 64 at 126.00 s, with
zero extra time or circulation. The v14 reproduction had taken 247.05 s,
an extra 121.05 s, about three nominal circuits. The overlapping-envelope
stuck-actuator regressions give zero false higher-setting credit. These
checks measure specific faults. Agreement between two implementations
sharing physical predicates cannot establish absolute sensor accuracy.

## Historical physical evidence

Reprocessing registered exposures reproduced all five fixed +40 mm
intervals within one microsecond of the archived rounded results.

| Clip | Seconds |
|---|---:|
| L47 | 48.527977 |
| L48 | 44.738079 |
| L65 | 42.411432 |
| L67 | 41.847526 |
| L80 | 43.025173 |

L67 used inferred 57. Its two empirical radii sum to 20.16 ms. The
original landmark measured 41.866166 s and the center plane 41.847107 s.
The indexed microphone produced 4,038 analysis windows. Median first
harmonic levels were −41.80 dBFS at inferred 57 with rail above 2.4 V
and −83.53 dBFS at zero with rail below 0.05 V in magnitude. Relative to
first exported nonzero demand, the first excitation window straddled
−38.5 to +89.5 ms, filtered rail exceeded 0.05 V at +352.4 ms and the
first resolved rear displacement occurred at +1.974 s. This was a ramp.
It cannot qualify a direct step, identify shaft speed or establish
thermal safety. See `past.py`, `past.log` and `L67.json`.

## Station deployment and stress

The first control-only deployment of `aa99ea96` hit a lost ROS service
response. The bridge applied the interval but timed out sending the
reply. The 98.47 s transaction restored v15 automatically and verified
idle. The following test exposed a separate discovery delay of about
eight seconds. Configuration now allows 25 s for discovery and up to
three 2 s waits for identical absolute settings. This path never retries
motor demand. The final build from `c522c62e` matched 411 manifest entries.
Control v18 activated at 15:20:24 PST, initialized at 15:20:49 and passed
the full 54 s replacement transaction at 15:20:58. Bridge and telemetry
kept v12. The v13 camera automatically restarted after a libcamera
RequestPending assertion at 15:14:52. Systemd started its replacement
14 s later. The underlying libcamera failure remains possible.

Private DDS used a separate IPC and loopback namespace, a pseudo-terminal
and synthetic feedback. The physical Uno was outside this path. The test
discarded a pending configuration reply and verified automatic retry,
recorder kill, local stop, manual takeover, expired ADC, forced conductor
exit, neutral restart and B persistence. The test reader simulates expiry.
The 7.30 s gap from a killed writer to the next zero is an intentional
absence of renewals. It cannot measure hardware watchdog or brake timing.

| Private path | v15 earlier record | v16 two compilers and storage | v18 isolated retry |
|---|---:|---:|---:|
| Nonzero request and terminal matches | 79/79 | 94/94 | 84/84 |
| Maximum decision through local dispatch, ms | — | 32.762 | 32.416 |
| Maximum decision through PTY receipt, ms | 55.750 | 93.085 | 79.374 |
| Maximum adjacent active renewal, ms | 98.620 | 154.194 | 125.781 |

These are distinct load cases. v18 private dispatch median/p95 were
5.43/16.13 ms. Decision through receipt was 23.80/60.76 ms. Thread CPU
through dispatch peaked at 3.33 ms. A separate two-compiler v18 run
rejected an idle preview at feeder age 357.88 ms. A harness path error
then aborted before acquisition. Another doubled-stack trial stopped
on expired feeder feedback 4.856 s into the synthetic check during
recorder replacement. No expiry or clearance gate was relaxed. This
outcome limits the demonstrated load envelope. The final private test
ran without the additional compilers. The live passive test below adds
compiler and storage load to Station's own stack.

## Timing on Station

The same unpaced adapter benchmark ran at both revisions. The delayed
case uses seed 721 with 40–1800 ms delivery after the first second.
`ms` measures real time spent per adapter call. CPU covers the whole
plant run. RSS is process high water. Scheduling, clocks and host
temperature varied between tests. These samples do not isolate the
cost of the code change.

| Station benchmark | p50 / p95 / p99 / maximum ms | CPU s | RSS KiB |
|---|---|---:|---:|
| v15 direct | 0.448 / 0.681 / 0.953 / 4.769 | 8.114 | 38808 |
| v18 direct | 0.546 / 1.072 / 1.907 / 5.974 | 10.286 | 38964 |
| v18 direct under compile, recording and storage | 0.692 / 3.374 / 5.020 / 12.315 | 12.415 | 38736 |
| v15 delayed | 0.316 / 0.617 / 0.861 / 3.884 | 7.867 | 38936 |
| v18 delayed | 0.381 / 0.761 / 1.138 / 4.815 | 9.366 | 39092 |
| v18 delayed under compile, recording and storage | 0.571 / 2.374 / 4.735 / 12.192 | 13.200 | 38864 |

All six simulations scored 16 intervals. Direct and delayed cases
took 733.55 and 825.80 simulated seconds respectively. The latter used
the slower parking approach. The maximum measurement delay was 6.099 s.
The change added no circuits, false exclusions or traction interruptions
to these benchmarks. The timed calls did not include a physical serial
transfer. The private measurements above cover that software path.

## Earlier passive observations

Session `1797636061855697287` recorded 42 seconds plus the observation
tail alongside compilation, storage and the unpaced benchmark. All 741
timer rows were present, including 165 post-trigger rows. Demand and
all 738 fresh rail reports were zero. The 677 fresh paired observations
had median 113.31 mA Station and 56.65 mA far. The owner lacked fresh
pairs on 64 ticks and rail on three. Timer spacing peaked at 175.19 ms.
334 rear exposures ranged from +65.64 to +66.38 mm. Processing lag
reached 1.561 s. No crossing. The microphone retained 2,381,760 samples
and yielded 1,547 analysis windows. The largest observed clock residual
was 4.27 ms. Missing feedback in this overload case would inhibit drive.

Repeated 32 s observations plus the tail used two parallel C++17
compiles of StringUtils and 4 MiB synchronized writes. Each of these
three trials completed 14 compiles. No unpaced benchmark ran. Weights
refer to control, telemetry and bridge. Temporary cgroup changes were
restored automatically. A missing tick means no reading inside the
250 ms decision limit. The count includes consecutive stale ticks.

| Session | Weights | Rows | Missing feed / rail | Worst spacing ms |
|---|---|---:|---:|---:|
| 1797636170898003167 | 200 / 200 / 200 | 689 | 28 / 1 | 216.22 |
| 1797636262894427313 | 800 / 200 / 200 | 807 | 21 / 0 | 81.24 |
| 1797636321696661250 | 800 / 600 / 500 | 785 | 7 / 1 | 127.24 |

The timing issue persisted even when timer spacing improved. All three
cases recorded zero demand, zero on every fresh signed rail reading, no
lost sequence numbers and no crossings. The measured absence of drive
does not establish isolation.

### Dedicated control share

Control v19 uses `oasiscontrol.slice`. The conductor and its existing
workers compete directly with system services and login sessions. No
CPU is reserved. The control release, camera and user services continue
to share the host. The control runtime files match v18. The 52.30 s
replacement verified one connected writer, one bridge, PID 1's retained
reference to inode 2162 and the bridge's sole active serial descriptor.
The maintenance script now parses numeric zero exactly and recognizes
completed operations when replacing another service. An 88-case
admission matrix covered terminal and active phases, nonzero and
fractional signed demand, and ongoing capture.

Session `1797636525080335011` used the same 32 s observation, native
audio, two concurrent compilers and synchronized writes. It completed
10 compiles. Of 803 decisions all had rail and 802 had paired feed.
The missing pair was at +10.483 s. A newer acquisition reached the
following decision. Worst spacing was 146.22 ms. Median/p95 image
processing took 666/1053 ms. The maximum clock residual was 0.724 ms.
Station and Mac batch replay matched the 803 timer rows, 458 optical
points, command and electrical streams and zero crossings. Across
1,226 spectral windows the largest numeric difference was 7.11e-14.

Repeat `1797636618529754087` is identified by its recording header.
The repeat completed 10 compiles and 801 timer rows, every one with
fresh paired feed and signed rail. Peak spacing was 92.88 ms. All
signed rail observations were zero. Median feeder RMS was 112.22 mA
Station and 55.56 mA far. 499 registered rear exposures stayed between
+65.64 and +66.38 mm. No crossings or missing trace rows occurred.
Both runs used identical deadlines. This improves measured availability
at the cost of lower compiler throughput. One stale observation across
the two tests remains a genuine interruption risk. Neither load test
establishes physical capability to complete a lap under load.

## Earlier cost and reproducibility

The Mac retained clock starts at 14:52:23 PST. The last passive repeat
finished at 15:31:02, 38 min 39 s later. Earlier inspection and final
reporting are outside that interval. The local `costs.csv` lists start,
finish, version, status and raw log per job. Four Station builds took
182.79 s, three switch transactions including rollback 204.13 s, private
integration attempts 483.60 s, and six passive jobs 281.51 s. Engineering
and review overlapped detached work. Separate active engineering time
cannot be recovered from these wall times. The private failures and
software downtime are included, with their outcomes above.

No powered attempt, no manual driving, no moving recovery, no avoidable
physical interruption, no unproductive physical circulation and no manual
intervention occurred. The one agent corrected startup, test setup and
scheduling outside the driving loop. Physical movement milestones,
launch-to-return ratio, flying pace, parking accuracy and measured
physical failure costs are unavailable. No credit comes from simulation.

Run the control package tests with control, drivers, perception and the
project OpenCV build on the Python path. On the Mac 527 control tests
passed. The driver suite passed 197 with one skip. Formatting, import
order, lint and type checks passed for the changed modules. The archive
test exercises the Station socket owner with a synthetic microphone,
velocity, acceleration, brake and stop, reversed delivery, unknown
applied count, and a clock discontinuity. Native recordings and the
independent historical film remain outside Git.
