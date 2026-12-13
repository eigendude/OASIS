# Train anomaly detection in shadow mode

The watch listens on the recording Mac. It writes local files and has no
command publisher, control client, stop callback or intervention option.
It works alongside the [full session recorder](train-observation.md).
For a motor study, keep the full recording. A watch saves selected windows.

## Running the watch

In a terminal with the workflow alias, run `train watch`. The equivalent
executable is `train.sh watch`. Use a second terminal for status and notes.

```bash
train watch --status
train mark "Brief hesitation near the far feeder, car stayed on rails"
train watch --stop
```

Ctrl-C in the watch terminal also finishes a capture. A note records the
time of entry. Include any delay or uncertainty in the text. Physical
outcomes such as an S-curve derailment or **3 foot failure** belong in
operator notes. The detector cannot see wheels, locations or impacts.

One watch and one full recorder can run per data root. `train status` and
`train stop` keep their full-recorder meanings. Use `TRAIN_DATA_DIR` or
`--data-dir PATH` consistently. The default is `~/train-data`. A live
watch is a foreground process with a local lock and no boot registration.
Use `--duration SECONDS` for a limited observation. An interrupted process
can leave its last status snapshot, so use the CLI to check the lock.

For a completed recording, offline replay runs in a separate output
directory. It reads the manifest and the native, unresampled
`samples.jsonl` in receipt order. It never creates a ROS node. It does
not invoke a bag player. The pure Python CLI also works without sourcing
ROS when the package is on the import path.

```bash
session="$HOME/train-data/sessions/20261213T012335.967167Z-0d3a7da3"
train watch --replay "$session"
PYTHONPATH=oasis_control python3 -m oasis_control.cli.train_cli watch --replay "$session"
```

Each command above produces a separate report. To adjust a screen, pass
`--config PATH` with a flat JSON object. For example, the following
settings ask for an additional high-current observation and two successive
qualifying redistribution windows. These settings miss some short events.

```json
{"high_samples": 5, "share_samples": 2}
```

Unknown keys, nonpositive values and inconsistent bands are rejected.
[Thresholds](../oasis_control/oasis_control/train/incidents.py) lists the
default values, units and consistency checks. Configuration affects only
the observer. A different `controller_ms` changes its comparison deadline.
Station still enforces its own 250 ms watchdog.

## Evidence recorded

Each watch gets a unique directory in `~/train-data/reports/watch/`.

| File | Interpretation |
| --- | --- |
| `report.json` | Source, revision, effective thresholds, sample and pair counts, clipped A0 count, openings by kind, active evidence, phase and clip status. Updated about once a second while live. |
| `incidents.jsonl` | One JSON object per opening or close. Join on kind, source and detected_ns. Notes have kind operator_note, operator_ns, received_ns, note and clip. |
| `clips.jsonl` | Index of completed clips with first and last receipt times, row count, ring capacity and post-window truncation flags. |
| `clip-*.jsonl.gz` | Unresampled observations with native header, observer receipt, DDS timestamps and publisher metadata where available. |

Times are integer Unix nanoseconds. **onset_ns** is the first qualifying
sample stamp or missed deadline. For a share change this is the later of
two compared pairs. **detected_ns** is when sufficient evidence reached
the observer. **closed_ns** is the time of the subsequent closing update.
Evidence and command context on both edges describe the opening. Look at
`resolution` before inferring recovery. `load_returned` means the pair
left its idle band. `demand_changed` and `evidence_lost` leave physical
recovery unknown. No synthetic recovery is issued at end of input.

By default each edge and mark retains up to 45 s before and 15 s after
observer processing. Use `--pre-seconds` and `--post-seconds` to adjust
the window. Triggers during an open clip extend it. The ring holds at most
24,000 rows. At start, end or process interruption, less history may be
available. Clips pause at 512 MiB per watch or below 1 GiB of free space,
checked once per second. Small incident logs continue while storage allows.
A null clip indicates unavailable capture. A hard kill can leave an
unfinished gzip file. Check the clip index. Clips may lack the detector's
prior history, so reproduce a result from the full session.

## How the detector works

`TrainDetector(start_ns, limits)` in
[supervision.py](../oasis_control/oasis_control/train/supervision.py)
consumes plain [Record](../oasis_control/oasis_control/train/record.py)
objects with dictionary payloads. Call `update(record)` in receipt order,
and `advance(now_ns)` during observation gaps. Each returns new incident
edges. Inspect `state.active`, `state.phase` and `state.mode` at any time.
Create a fresh instance per stream set or session. A backwards observer
clock raises an error to prevent merging incompatible timelines.

The [ROS adapter](../oasis_control/oasis_control/nodes/train_watch_node.py)
subscribes best effort and checks deadlines on a 20 ms spin timeout. Live
scheduling can delay checks. Replay checks at each callback and at the
recorded end. A total communication outage may therefore appear later in
offline detection time than in a running watch. Header comparisons assume
synchronized source and observer clocks. A stale or skewed sample cannot
establish whether the publisher or transport failed.

| Observation | Default rule | Interpretation |
| --- | --- | --- |
| Command context | Station target after mode selection, boost and limiting. Explicit E-stop and neutral gates inhibit demand tests. A sign change, launch, release or magnitude step over 0.5 V updates the phase for about 400 ms. | Accelerating, braking, reversing, forward, reverse and stationary describe requests. Wheel movement needs independent observation. |
| Contact loss | Three driven pairs within six consecutive idle pairs. Station below 0.14 A and far below 0.06 A, absolute rail at least 1.5 V and absolute target at least 2 V on qualifying pairs. | A low-load warning. Brief polarity changes can occur during retries. A released target contributes no new evidence. Subthreshold or shorter interruptions can be missed. |
| Feeder redistribution | Compare pairs 200 ± 50 ms apart while target and rail agree in sign. Require a shift of at least 15 percentage points, a drop of at least 40% on the losing feeder and target span at most 0.5 V. One window opens a review. | The two RMS magnitudes form a relative index, I_station / (I_station + I_far). No total RMS current is inferred. A location alone never triggers a review. |
| High current | Four consecutive readings above 0.45 A at Station or 0.30 A at the far end. Each feeder counts separately. | Warning for possible excess load. Starts and reversals can exceed this heuristic. No motor rating is implied. |
| Driver and meter indications | An increasing FF1 or FF2 count or an asserted meter overcurrent bit produces a critical event. First counts establish a baseline. Decreases indicate a reset. | A stable counter ends the observed increase. It cannot confirm hardware recovery. |
| Voltage loss | After 400 ms of same-sign demand of at least 2 V, two successive signed rail readings below +0.5 V in the requested direction. | Includes opposite polarity and near-zero voltage. A release or interlock ends the check. |
| Input interruption | For active trigger, kid stick, A/X or hold/park context, check 250 ms from the last fresh device stamp after discovery. Compare against arrival at this observer. | A report gap cannot prove loss of ownership at Station. Check Station's own decisions. |
| Rejected or missing decision | Join device address and exact original input stamp in either delivery order. Three rejected active reports or three unmatched active reports after a 300 ms join allowance. | Rejection may reflect ownership, neutral gating or E-stop. Unmatched observations can reflect capture loss. |
| Data quality | Allow 3 s for initial discovery. Watch periodic streams for silence over 350 ms, or 1 s for idle controller and IMU. Check stream continuity, timestamps, core field finiteness, meter status and ADC rail pins. | Check hardware event topics only as context. Their silence is normal. A0 clipping is counted separately. |

The two meters must have the same acquisition timestamp. A missing partner
cannot substitute for a zero. A partial pair expires after 350 ms or when
both ordered streams pass it. Intervals over 160 ms break persistence.
The most recent measured conductor differential and Station target must
each be within 160 ms of the pair. Missing or invalid ADC telemetry
invalidates the held rail estimate. A fresh snapshot can still lag the ADC.
The code retains supply observations but never uses A0 or native watts to
decide whether traction is present.

## Stop authority

The only new Station capability is the in-process bound method
`StationInput.engage_estop(source: str) -> None`. A future supervisor
can receive just that `Callable[[str], None]` on Station's serialized
executor. It needs no controller report or ownership. Repeated calls leave
the stop latched. No clear, toggle or motor command belongs to that
interface. There is no connection from the watch to this capability.

The existing PS5 B edge remains the emergency toggle. A driver must meet
the neutral interlock after a release. The watchdog, ownership checks,
free control, park, kid and hold mappings remain in StationInput. The
latch resides in the running process and cannot guarantee persistence
across a restart or physical braking after a hardware communication fault.

## Validation

Run the repository suite from the OASIS root. The fixture test checks the
twelve sample SHA-256 digests and replays every observation locally. It
skips unavailable recordings on machines without them. The explicit
fixture path in the second command makes missing recordings a test failure.

```bash
ROS2_DISTRO=lyrical tox
TRAIN_FIXTURES="$HOME/train-data/sessions" .tox/py315/bin/pytest oasis_control/test/test_train_replay.py
```

See the [Motor 06 regression report](train-motor-06-regression.md) for
latencies, false alarms, sensitivity and unknowns. All thresholds are
provisional. Check a separate vehicle, load and track configuration before
drawing conclusions about generalization.
