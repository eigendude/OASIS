# Station train control

**Offline and passive only.** Station owns the clock and decisions. There is
no motor publisher, serial client, arming service or powered launch option.
The only sink for nonzero proposals is the in-memory plant. Live observations
enter a second controller with no authority, clearance or endpoint. The
installed conductor, bridge, camera and telemetry are independent of this code.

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
A decreasing rear coordinate followed by a leftward zero crossing yields
one interpolated exposure at print center. The camera is normally clear for
most of a lap. A changed print, camera or panel requires fresh calibration.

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

## Control contract and failure review

[Motion](../oasis_control/oasis_control/train/control.py) takes explicit
seconds and a bounded sample per channel. It returns one unsigned D5
proposal (forward only here), phase, cause and timestamps. Station runs
Python in a separate process. ROS, OpenCV and storage have independent
processes, depth-one subscriptions and nonblocking datagrams. Each tick
drains at most 32 rows and selects newest source per channel. Skipped frames
are disposable. The observer never uses a backlog as a reason to reissue an
old decision. A slow writer can lose trace rows. Verification checks sequence,
count and both decisions against the closed trace.

| Maneuver | Evidence and consequence |
|---|---|
|Acquire or restart|Require authority, endpoint, surveyed forward clearance, confirmed zero rail and count for five nominal exposures (333 ms), plus a stationary covered panel. After witnessed departure, a supported unseen restart needs separate clearance. Keep direction, last pose, velocity, estimated coast, prior demand and response history. Never reverse.|
|Launch|Require two advances above the 2 mm jitter band. First movement cannot taper torque. Keep the qualified start demand through the grade until a witnessed return. Charge stationary exposure only after measured response. A loaded failure gets one higher qualified count if available. Sustained high or quiet unseen load ends unresolved.|
|Rolling|Track conditional elapsed lap fraction from the qualified time range. Loss of sight is normal. A missing crossing can cost a score without costing power. The test bound allows two slow circuits. No inference of a unique position, derailment or rest outside view.|
|Approach and brake|After reference, reduce drive for the next approach. Reacquire the moving rear. Project delay plus one decision period and exponential coast. Stop on contradiction or when 2 mm plus age × speed bound exceeds tolerance. Require both electrical zero and covered rest inside the band.|
|Interruption|A control lapse, missing endpoint, lost authority or expired required feedback gives zero. Reacquire at zero without discarding accepted stationary evidence. A manual takeover, E-stop, thermal alarm, overcurrent or confirmed mechanical incident latches a hold. Pickup suspicion never triggers an automatic reseat request.|

The 50 ms period follows Station's existing refresh. The [independent
bridge](motor-pwm.md) requires fresh zero, advancing writer time, less
than 100 ms through dispatch and continuity under 250 ms. The Uno watchdog
uses 250 ms even inside a partial frame. In [simavr](../oasis_mcu/test/README.md)
last rise was 249.8682 ms. No reset or bootloader behavior was tested.
The plant models inhibition separately. A missing rail observation expires
at one watchdog interval. Feeder pairs allow two 10 Hz periods plus a tick.
A fresh image may use three 15 Hz periods plus two ticks for delivery.
Queued, delayed, reordered and clock-invalid samples cannot replace current
evidence. The differential response gate allows four 73.53 ms filter
constants plus one watchdog interval. These are engineering budgets.

**Failure classes.** L67/L90/L97/L107/L109/L117 motivated latest-source
selection. L87/L89/L110–112, R86 and L96 lose the separate supervision,
wireless and shared-camera scheduling dependencies. R88/R93 no longer need
repeated admissions. R46/R47, R76/R77 and L115/L116 motivated sustained drive
and measured, cumulative recovery limits. L82, R81 and R85/R105 rule out
location gates and instantaneous contact diagnoses. R106/R110 show why
more torque cannot be an unconditional recovery. OS starvation, unnoticed
pickup loss, a hidden jam at ordinary current and sudden rollover remain
possible. A timeout limits exposure without diagnosing the cause.

## Motor 01 and cost

[Study](../oasis_control/oasis_control/train/motor01.py) accepts only a
supplied ladder. Three matched same-direction crossings produce two
consecutive laps. Demand changes, interrupted output, unresolved response
and contradictory frames break the chain. The first settled crossing anchors
a new window. The slowest qualified time must be less than twice the fastest
to reject doubled intervals. Continue while both measured laps leave room for
their spread, peak load stays in bounds, mean time improves and exceeds
20 s, and a higher qualified count exists. Run a lower setting before an
independent repeat of the fastest clean pair, then 55 and parking.

Only [simulation](../oasis_control/oasis_control/train/simulate.py) supplies
limits. The 6.4 m route, drag, 0.5 s acceleration, 120 ms braking time,
current limits, ±20% pace bands and higher-count table exercise decisions.
55 and 57 use historical pace anchors. The 3.1 s start allowance covers a
3.071 s observed start. The retry model limits suspected stall time to two
such starts and cumulative squared duty × seconds to one loaded slow leg.
These values do not establish safe energy, temperature or speed.

| Simulation | PWM pairs in order | Elapsed / driving / zero s | Returns / launches | Laps/h | Avoidable stops/lap | Rest mm |
|---|---|---|---|---:|---:|---:|
|Clean|59, 64, 68, 72, 75, 72, 75, 55|749.2 / 748.2 / 1.0|1/1|76.88|0|56.58|
|Faults|same, all 16 laps scored|948.1 / 945.1 / 3.0|3/4|60.75|0.125|54.30|

The simulation integrates proposed drive time up to the watchdog cutoff.
The fault run recovered three times. Detection / zero-to-witnessed-motion /
interruption-to-return took 3.10 / 0.50 / 38.10 s for loaded start,
0.25 / 19.65 / 20.50 s for rail loss and 0.30 / 9.25 / 9.90 s for a freeze.
Off-camera movement can precede its witness. Costs to resumed progress
were 38.1 physical and 30.4 software seconds, excluding subsequent lost
scoring opportunities. Acquisition took 0.35 s. No manual or Codex events
were injected. These counters require explicit events. Fastest simulated
pair at 75 was about 20.14 s per lap. No physical speed above 57 is qualified.

## Station measurements, December 18

Detached on Station (Pi 4, Lyrical, Fast DDS). The separate deployment
changed during this task. Bridge and control went from inactive to active,
still disabled at boot. Neither was operated by this test. Both runs below
used local raw 640×480 RGB, CameraInfo, paired meters and optional
`traction_voltage`. All 2,153 received rail publications read zero.
This cannot establish electrical isolation. No live proposal was nonzero.
Station and far medians were about 118 and 52 mA. The stationary rear
estimate was about 66 mm. The load run added delayed processing, depth-one
callback replacement, a camera process restart and fsync per trace row.

| ms, median / p95 / p99 / max | Baseline 60 s | Load 120 s |
|---|---|---|
|Simulated renewal interval|49.99 / 51.84 / 53.25 / 58.39|49.99 / 51.86 / 53.26 / 64.56|
|Wake lateness|0.12 / 2.03 / 3.57 / 8.84|0.12 / 1.79 / 3.24 / 11.12|
|Cycle work|0.86 / 2.57 / 4.03 / 6.37|0.84 / 2.60 / 4.43 / 9.23|
|Work wall less thread CPU|0.00 / 1.37 / 2.75 / 4.54|0.00 / 1.37 / 3.03 / 8.52|
|Through simulated dispatch|0.57 / 1.52 / 2.68 / 5.43|0.57 / 1.46 / 2.85 / 9.00|
|Exposure age|156 / 187 / 204 / 236|167 / 471 / 558 / 663|
|Camera DDS to callback|6.6 / 11.1 / 13.2 / 25.1|7.5 / 82.8 / 169 / 236|
|Pair age|40 / 42 / 44 / 90|47 / 48 / 50 / 99|
|Rail publication age|33 / 51 / 53 / 65|27 / 51 / 55 / 102|

All 1,201 and 2,401 cycles replayed, with 403/722 poses and 573/1,172
pairs. Worst renewal margin was 185.44 ms. The final packaged 60 s stress
repeat also replayed on Station and Mac (1,201 cycles, 344 poses, 571 pairs,
702 voltage publications, 59.68 ms maximum renewal interval). A separate
45 s stress run overlapped a Mac build of the Uno application and simulator.
All 901 rows replayed, with a 56.45 ms maximum renewal interval. The first
full-grid detector took 580 ms median versus 25.6 ms baseline for registered
sampling. Work minus thread CPU includes preemption and waiting. These
measurements exclude physical DDS-to-serial dispatch. No real-time guarantee
or controlled network-delay test follows. Normal execution uses local data.

**Before power.** Physical docking fails the test envelope at typical live
age. With ±15 mm tolerance, 2 mm noise and 360 mm/s bound, only 36 ms
remain for age. Measure speed-specific braking, tracking through moving
approaches and uncertainty before changing that bound. Validate forward
clearance, grade starts, rolling load, safe current-duration and thermal
limits, pickup discrimination and mechanical containment independently.
No camera-free stall sensor or reverse maneuver is qualified. A future
isolated hardware adapter must establish applied output and fresh feedback,
honor the existing neutral/manual and E-stop path, and verify deployed
watchdog, writer, direction and reset behavior with traction physically
isolated. No part of this study authorizes that change.

## Reproduce

From the OASIS root in the prepared Mac environment, inside the fleet
command wrapper, use Python directly. No ROS rebuild or service install
is needed. Use a new artifact directory for each run.

```bash
export PATH="$PWD/.tox/py315/bin:$PATH"
export PYTHONPATH=oasis_control:oasis_drivers_py:oasis_perception_py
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
```

A simulation journal records inputs, decisions and plant state per tick.
Resume replays from the beginning and adds explicit virtual downtime.
Deployment still needs durable restart validation outside simulation.
The [firmware simulator](../oasis_mcu/test/README.md) is a separate build.

For a detached passive repeat from the Mac use a fresh run name in place
of `review` on subsequent runs. The destination is outside the deployment.
The system NumPy path matches Station's OpenCV ABI. SSH returns after dispatch.
Inspect the matching JSON summary, JSONL trace and verified row count under
`~/.local/state/oasis/train-shadow/review` on Station.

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
rsync -a --rsync-path='.local/bin/oasis-agent-run --emoji 🚉 --label TrainShadow rsync' --exclude=__pycache__ "$s/" oasis-station:.local/state/oasis/train-shadow/review/
)
run=$(cat <<'END'
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_DEFAULT_PROFILES_FILE=/etc/oasis/fastdds-registration-only.xml ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
source ~/Documents/oasis/ros-ws/oasis-lyrical/install/setup.bash
export PYTHONPATH="/usr/lib/python3/dist-packages:$PYTHONPATH"
cd ~/.local/state/oasis/train-shadow/review
export PYTHONPATH="$PWD:$PYTHONPATH" PYTHONDONTWRITEBYTECODE=1 ROS_LOG_DIR="$PWD/roslog"
python3 -m oasis_control.nodes.train_shadow review.jsonl cal --seconds 60 --stress > review.json &&
python3 -m oasis_control.nodes.train_shadow review.jsonl --verify > verified.txt
END
)
ssh oasis-station "~/.local/bin/oasis-agent-run --emoji 🚉 --label TrainShadow --detach review bash -c '$run'"
```
