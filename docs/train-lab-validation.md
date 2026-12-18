# Station measurement validation, 18 December 2026

See [the operating contract](train-control.md), [commissioning evidence](motor01-commissioning.md)
and [the pre-consolidation record](train-validation.md). The Mac evidence
directory is `~/.local/state/oasis/train-consolidation`. Station's logs,
source archives and isolated terminal traces remain under
`~/.local/state/oasis/motor01-commission/{lab,lab17,lab18,stage}`.

## Software comparison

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

## Simulation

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

## New passive observations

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

## Cost and reproducibility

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
