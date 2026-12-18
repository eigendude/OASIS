# Station train control

**Offline and passive operation only.** Station owns the clock and decisions.
Only the in-memory plant receives powered proposals in the supplied runs.
The Station writer adapter is dormant. No physical configuration is supplied.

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
most of a lap. Use a clear pair after launch to distinguish a return from
departure. In L29 the entering edge barely changed for 400 ms before
regular advance. Keep the crossing armed through this ambiguity. Require
resolved motion on that return before diagnosing a visible stall. The
independent overload and unresolved-load limits still apply. A changed
print, camera or panel requires fresh calibration.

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
Overflow breaks correspondence. Beyond the window a recording can still
be scored offline. A correction never rolls back a command or the clock.

Every tick integrates local rear position and signed velocity from the
last usable optical segment through the intervening requests, applied
counts and rail readings. For each held segment, velocity approaches the
count-specific speed exponentially. Integrate displacement as target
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
reached 52.7 ms. Keep the 800 ms limit for a clear sign change outside
both noise bands. Velocity and near-zero trend still need ≤500 ms between
corresponding points. These gaps refer to exposure separation, independent
of delivery time. The L67 fixture gives identical nanosecond crossings for
all six fixed delays and mixed, shuffled delivery with a duplicate.

## Control contract and failure review

| Maneuver | Evidence and consequence |
|---|---|
|Stationary verification|A covered panel within 2 mm for 333 ms after confirmed electrical zero. Preserve it while zero remains uninterrupted.|
|Breakaway|Require authority, endpoint, forward clearance, paired feeders and known applied output. Evaluate only after rail response. A loaded failure permits one higher qualified effort.|
|Departure|Two resolved advances witness movement. Keep launch torque through the grade even if those images arrive late.|
|Acceleration|Propagate the changed drive with inertia. Exclude transitions from steady laps.|
|Cruise|Renew only on a new decision with independent electrical protection and clearance. No camera or controller heartbeat.|
|Off-camera travel|Maintain conditional progress. A sustained abnormal load limits exposure even where the cause is unresolved.|
|Return|Two clear views arm a decreasing rear crossing. Leaving a stationary covered mark does not count.|
|Scoring|Finalize in exposure order four seconds behind the control clock. Split electrical aggregates at that edge. Skip unmeasured laps without stopping.|
|Speed change|Confirm applied count and settled rail, then establish a new same-setting anchor. No mixed-drive credit.|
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
No launch file, service, timer or shadow path selects this adapter.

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
controller keeps two laps and a count even if missing every third crossing
prevents progression indefinitely. Only offline reporting keeps all laps.

Only [simulation](../oasis_control/oasis_control/train/simulate.py) supplies
limits. The 6.4 m route, drag, 0.5 s acceleration, 120 ms braking time,
current limits, ±20% pace bands and higher-count table exercise decisions.
55 and 57 use historical pace anchors. The 3.1 s start allowance covers a
3.071 s observed start. The retry model limits suspected stall time to two
such starts and cumulative squared duty × seconds to one loaded slow leg.
These values do not establish safe energy, temperature or speed.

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

### Delivery trials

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

## Passive Station measurements, December 18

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

**Before power.** Independently establish applied D5 and direction,
feedback timestamps, containment, clearance, thermal limits and the
deployed watchdog and manual handoff with traction physically isolated.
There is no count acknowledgment today. A duty request cannot fill that
field. Qualify grade starts, slow rolling and a missed pass under load,
then braking distributions at the actual approach settings, with
independent moving observations through the intended prediction horizons.
Verify pickup discrimination and failure protection. No camera-free stall
sensor, reverse maneuver or Motor 01 speed above 57 is qualified. The high-speed
ladder, parking tolerance and crawl are simulation inputs only.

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
e="$d/studies/train-phase2e5"
python -m oasis_control.train.approaches "$e"/{l37,l43,l46}/data/sessions/* --save "$a/fit.json"
python -m oasis_control.train.approaches "$e"/{l47,l48,l65,l67}/data/sessions/* --save "$a/test.json"
python -m oasis_control.train.delays > "$a/cases.jsonl"
```

A simulation journal records inputs, decisions and plant state per tick.
Resume replays from the beginning and adds explicit virtual downtime.
Deployment still needs durable restart validation outside simulation.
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
