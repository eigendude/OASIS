# LEGO AI manual driving capture

Run `train start` on the recording Mac. Wait for **All periodic streams
received** before the first maneuver when possible. Drive normally with
the PS5 controller. **B still toggles the latched E-stop.** Press Ctrl-C
in the recording terminal to finish. Let the export finish before moving
the files.

```bash
train start
```

In another terminal on the same Mac, use `train status` to see the active
session and `train stop` to request a clean close. These commands use a
local file lock and a session-specific stop file. They never signal a
motor process. Only one recorder can use a given data root at a time.

Use `train estop` to request a latched stop from an updated Station. Check
the acknowledgment. See [supervised traction](train-traction.md) for
ownership, READY, A confirmation and recovery.

For independent incident capture and operator notes, see the
[shadow watch](train-anomaly-detection.md).

### Describe a run

All metadata is optional. Repeat motor IDs in installation order, preserving
leading zeros on tape labels. List the wagons in physical order and record
which end comes first in the notes.

```bash
export TRAIN_DATA_DIR="$HOME/train-data"
train start --motor 07 --motor 11 --wagon boxcar --wagon gondola \
  --direction left --purpose 'steady manual laps' \
  --hardware 'two ACS37800 feeders' --calibration 'bench log 3' \
  --notes 'engine end first'
```

The default root is `~/train-data`. Override it with `TRAIN_DATA_DIR` or
pass the same `--data-dir PATH` to start, status and stop. Keep the root
outside source checkouts. Use `--station-revision HASH` for the deployed
Station build when known. The recorder reads its own Git revision locally.
Unspecified metadata stays null. `train start --duration 30` limits the
capture to 30 seconds including discovery. Run `train start --help` for
all options.

### Files and recovery

Each start creates a new UTC timestamped directory with a random suffix
under `sessions/`. The root also reserves `motors/`, `loads/` and
`reports/`. The absolute session path is printed at startup.

| File | Contents |
| --- | --- |
| `manifest.yaml` | JSON-compatible YAML with session ID, Unix nanoseconds, metadata, topic types, detector settings and close state |
| `telemetry/` | rosbag2 SQLite database with the original serialized ROS messages and a bag-only receipt after each sample |
| `samples.jsonl` | One row per native observation in recorder order, including all message fields |
| `events.jsonl` | Initial states, changes, detector edges and data-quality events |
| `passages.csv` | Obscuration and reappearance times, occlusion duration, fragments and start-to-start intervals in ns |
| `laps.csv` | Possible lap intervals, assessment and candidate laps per minute |
| `summary.json` | Per-topic counts, first and last receipts, maximum receipt gaps, missing streams, fault counts and saturation |

To rebuild the exports, set `session` to the path printed at startup.

```bash
train derive "$session"
```

This reads the bag offline and creates a fresh directory under `reports/`.
It never republishes a message. **Keep the bag off the live control
graph.** It contains controller reports and motor commands that a live
bridge could act on if replayed. Use the matching OASIS message definitions
and recorder revision to reproduce a report.

A normal stop closes the bag first. If the recorder is killed, the OS
releases its lock. A manifest may still say `recording` and have no end
time. Keep the entire telemetry directory together, including SQLite WAL
files. Run `train derive` on the abandoned session. It reads the database
directly even without rosbag2 metadata. The last unpaired message retains
its payload with unknown DDS timing. Messages still in transit or not yet
committed may be missing. A sample count of zero is explicit, including
in partial sessions.

### Interpret the signals

The recorder has no traction publisher, controller capture client or mode
control. It uses volatile best-effort subscriptions to avoid retained
startup values and retransmission pressure on the driver. It requests
every sample and never resamples. Discovery delay and packet loss remain
possible. Check the terminal's five-second silence reports and the saved
sequence discontinuities, stale data, missing streams and publisher changes.
Pin events and unchanged motor writes can be silent while idle.

Every sample has a topic, the original message, callback entry time
`received_ns`, DDS publication and receive times `source_ns` and
`dds_received_ns`, publisher ID and publication sequence when available.
All three times are integer nanoseconds. Message header stamps stay in
their native fields. Use a reader with 64-bit integer precision.
Nonfinite floating point values appear as strings `nan`, `inf` or `-inf`
in JSON. Original bits remain in the bag. The extra receipt records are
stored under `/oasis/observation/receipt` only in the file. SQLite rosbag2
stores just one timestamp per row, so ordinary bag counts include those
receipts. The exported sample counts exclude them.

All paths below are under `/oasis/`.

| Topic | Interpretation |
| --- | --- |
| `megapegasus/input`, `megapegasus/input/imu` | Complete mapped peripheral reports and independent motion samples. Keep the controller address, profile and stamp. |
| `station/traction_state` | Decision per input plus periodic snapshots and stops. Match `input_address` and `input_stamp_ns` to the peripheral header. Empty address and zero input stamp identify updates without a triggering report. |
| `station/traction_status`, `station/traction_event` | Optional ownership, operator prompts, command stages and timestamped transitions. Older sessions lack both streams. |
| `conductor/pwm_write_cmd`, `conductor/digital_write_cmd` | Actual outgoing commands. D5 carries PWM magnitude and D4 carries direction. Other pins can share these topics. |
| `station/conductor_state` | Signed software duty, measured supply and differential traction voltage in V, their standard deviations and FF1/FF2 counters. Its header dates the snapshot. |
| `station/estop`, `station/kid_mode` | Independent periodic state samples. E-stop also appears in the per-report decisions. Count transitions per topic to avoid double counting. |
| `station/checkerboard_status` | Binary detector output. True means visible. No camera exposure timestamp is present. |
| `conductor/analog_readings`, `conductor/digital_reading` | Source ADC batches with reference voltage and pin values, and digital inputs including hardware faults. |
| `station/supply_voltage`, `station/traction_voltage` | Native divider readings. Preserve both the raw batch and each scalar update. Treat full-scale A0 as invalid even when the reported uncertainty is zero. |
| `station/power/power_meter_0`, `station/power/power_meter_1` | Independent ACS37800 RMS current in A, RMS voltage in V, native active power in W, variances, status and overcurrent. Status values 0, 1, 2 and 3 mean OK, stale, disconnected and error. Zero variance can mean unknown. |

The selected mode is free, kid, park or hold. The E-stop and neutral
interlock are separate flags. A rejected input can still toggle B.
`requested_command` is the signed mode request in nominal-voltage units
before ordinary boost. A park ramp already includes its boost. The signed
`target_voltage` includes limits and deadband. The signed software duty
and `reverse` reflect the resulting command even when repeated hardware
writes are suppressed. There is no physical PWM readback or serial
acknowledgement on these topics. Use the measured differential voltage
and its uncertainty to assess response.

The divider measures a different quantity from either feeder's RMS
voltage. Keep both meters' power channels independent. Multiplying rail
voltage by summed RMS currents does not yield true electrical power.
The conductor's uncalibrated current field and its separate estimated
power topic are unsuitable for this calculation.

### Passages and manual observations

By default two consecutive matching reports confirm an edge. Set
`--debounce N` and `--gap-ms MS` to change the frame count and the
500 ms maximum gap or age. The first matching DDS publication estimates
the transition and the confirming callback dates its confirmation.
Source clocks must be synchronized with the recorder. Missing stamps,
backward time, stale observations, sequence gaps and publisher changes
break continuity. The raw observations always remain available.

A complete row spans a confirmed visible → obscured → visible sequence.
An initially hidden checkerboard or a recording ending mid-pass yields a
fragment. A complete occlusion alone cannot establish that the train
passed in one direction. The lap table compares successive complete
obscuration starts. Reversals, stops, parking, E-stop, discontinuities
or insufficient motion evidence prevent an ordinary candidate rating.
Even continuous commanded motion can involve several tall wagons,
wheel slip or a stall. Confirm single-wagon passages against operator
notes before interpreting `60 / interval_seconds` as laps per minute.
No track length or fixed 160 mm occluding length is assumed.

For low-voltage starts and sustained running, note the observed first
motion, coast and stall times. For positioning and reversing, record the
starting side and which edge was crossed. For ramps and steady laps, note
the load and any reversals or extra obstructions. Compare those annotations
with measured voltage, its standard deviation and each feeder's valid
current and power. A quiet session cannot establish a starting threshold,
position or safe automatic settings. No automatic tests, learned fault
classification or motor intervention run here.

### Build and verify

The Mac wrapper uses `~/Documents/oasis` or `OASIS_ROOT` and its normal
OASIS Lyrical environment. Build `oasis_msgs` and `oasis_control` on the
recorder and Station using the project build scripts. Activate the updated
conductor during planned maintenance, with the train stopped. A restart
resets in-process state, including a latched E-stop. Recording never
restarts the service. An older conductor leaves `traction_state` missing.

From the OASIS checkout run `ROS2_DISTRO=lyrical tox` in the CI shell.
Run the separate native bag test with the overlay loaded.

```bash
source oasis_tooling/scripts/env_oasis.sh
set +u
source "$OASIS_INSTALL_DIRECTORY/setup.bash"
export DYLD_LIBRARY_PATH="$OASIS_INSTALL_DIRECTORY/lib:${DYLD_LIBRARY_PATH:-}"
PYTHONPATH="$PWD/oasis_control:$PYTHONPATH" python3 -m pytest \
  --rootdir=oasis_control -q oasis_control/integration/train_bag.py
```
