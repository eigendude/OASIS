# Station train control and measurement

Station owns the experiment. The Mac can disconnect. The local command
client uses the existing private Station socket. Only the conductor
writes motor requests. The bridge owns the Uno. The conductor uses the
`oasiscontrol.slice` systemd CPU share alongside system services and
login sessions. A service replacement starts idle and preserves an
operator stop. See [commissioning](motor01-commissioning.md)
for the measured inputs, physical limits and warm replacement procedure.
[Previous measurements](train-validation.md) describe the earlier releases.

## Choosing an operation

Use the installed release's `motor01` executable on Station. The name
is retained for compatibility. These examples cannot start a motor.

```sh
./motor01 status
./motor01 ready
./motor01 ready --motor 02
./motor01 observe 30 --audio
./motor01 lap --preview
./motor01 lap 3 --preview
./motor01 lap --through --preview
./motor01 pair --audio --preview
./motor01 drive 5 --pwm 59 --preview
./motor01 move 20 --preview
./motor01 return --preview
./motor01 park --preview
./motor01 accelerate 50 --preview
./motor01 study --motor 02 --audio --preview
./motor01 check --profile /path/to/measured.json --preview
```

Use `ready` for installed evidence, pending measurements and live previews.
A preview reports missing inputs separately from live faults. A powered
request replaces `--preview` with `--clear` only when current clearance
has been established. This flag expresses an admission finding. It cannot
measure containment, identity, power removal or remaining exposure.
`stop` releases the autonomous writer or ends passive capture. The pad and
latched B stop retain priority. Status and stop need no ROS environment.
A successful submission means the request was admitted. Inspect the final
phase, reason and evidence before claiming completion.

| Operation | Completion |
|---|---|
| observe | Record signed manual demand, pose, voltage and currents for the requested seconds. Never acquire the writer. |
| check [seconds] | One start. Optionally cap time from first demand and test a lower setting after witnessed departure. End at the time cap, moving return or protection limit. |
| return | Witness forward re-entry after departure and a clear pair. First pixels alone are insufficient. |
| lap [N] | Default one. Continue through intermediate passes. On the final return brake, require the ordered finish and verify parked rest. |
| lap --through | Explicit through-route permission required. Stop after the ordered finish. Coast can take the rear out of view. |
| pair | Two consecutive 59 intervals then parking. The +40 mm finish is past the usual parking goal. Budget a separate approach around the loop. |
| drive | Hold a qualified start setting for the specified seconds from the first positive dispatch. Stop at the first tick reaching the duration. Report unresolved response separately. |
| move, accelerate | Stop from visual feedback. Verify zero, rest and displacement within the tolerance after reserving both endpoint errors. Accelerate also requires native pre-trigger evidence. |
| park | Approach with the measured braking profile and verify the rear within the goal band at rest on measured zero. |
| study | Score steady pairs, select the next admitted setting, separate and repeat the fastest, take the descending reference, then verify park. |

For a first attended measurement, `check SECONDS --supervised --preview`
uses [the timed check requirements](motor01-commissioning.md#first-bounded-check).
An explicit duration and independent manual stop evidence are required.

### Circuit and park

The [centerline](../oasis_control/oasis_control/train/track.py) starts at J00
where the Station Loop meets the long straight. Forward follows pieces
`S30 L10 R2 S8 R2 L4 R2 S8 R2 L10`. Each straight is 128 mm. Each R40 arc
is 40π mm. J01 is at 128 mm and J30 at 3840 mm. S1 through S4 are J40,
J52, J56 and J68. J78 wraps to J00 after a nominal 9909.238597 mm.
The flat drawing overshoots by 18.19 mm. Keep nominal piece lengths.
Physical centerline travel, grade and slip still require measurements.
The earlier simulator's 6400 mm fixture remains available for comparison.

For a surveyed print center `print_center_mm` in `equipment.json`,
subtract the camera rear coordinate and wrap at J78. Without this survey
report camera coordinates alone. The earlier L08 axle reference does
not locate J00. Use these separate witnesses in Station coordinates.

* A rolling return requires forward motion after departure. A parked
  circuit also needs a clear pair and one ordered decreasing bracket
  per winding across the fixed +70 mm rear plane. Require both signs
  outside 2 mm, within one second, after the fresh launch. Validate this
  plane and the approach to +105 mm on the fitted consist. Through mode
  instead witnesses the departure coordinate before stopping.
* Parking targets the same calibrated goal every time. The last pose
  is never the next goal. Report `nominal_travel_mm` as the winding
  count times nominal length plus departure rear minus arrival rear.
  Retain both endpoints. Resolve a finish to their combined 4 mm
  allowance. A shortfall beyond that allowance fails. A counted winding
  alone establishes neither the exact distance nor a flying interval.
* Flying intervals require matched +40 mm crossings, tighter timing and
  settled electrical evidence. A pair uses three crossings, then a separate
  approach for parking. Never credit the launch or park as a flying lap.

An optional `parking.transition` maps each qualified incoming count to
`[minimum_entry_mm_s, maximum_change_mm]`. Bound the slowest incoming
speed throughout the final approach and the longest travel from switching
to stable crawl under comparable conditions. Measure both on the fitted
train. Bound earliest return independently, including the starting pose,
load and grade. Reserve the full loss interval plus the time to cover the
change distance, entry-to-plane gap and 4 mm registration allowance at
the speed floor. This is the latest supported time to start slowing.
Without a row, keep the four-response-time allowance and geometric
reserve. Bound remaining slow travel against the approach budget.
A zero-only check or a cruise lap cannot qualify a crawl.

The [planner](../oasis_control/oasis_control/train/commission.py) uses
the same final cruise as the running controller. A pair needs an anchor
return and two complete intervals, each budgeted at the qualified slow
bound. The final cruise must cover delayed scoring (extended history,
bracket span and one decision). It runs concurrently with processing.
Convert the rest of the slowest return to time at crawl using the speed
ratio and check it against `approach_budget`. A parked lap instead slows
on its last requested return. Both plans include acquisition, launch and
settling, zero response, verified rest and shutdown reserve. Budget
transients at the current cap and sustained travel at the warning level.
Live peaks and missing feedback still consume the exposure allowance.

Recheck with elapsed time and actual debit before launch. A powered
retry must also afford a blind return at the applicable duty, a new
breakaway and the shutdown tail. With no qualified retry budget the pair
can start once. This does not prevent recovery before first dispatch.
Missing optional audio leaves an evidence gap. Only `accelerate` waits
for verified audio pre-trigger.

The shared parking controller predicts
from exposure time with the intervening drive history and measured
coast. It brakes on the live estimate while ordered crossings drain.
Require measured zero, braking decay, optical rest, a position in the
goal band, the ordered count and geometry supporting another request.
A lost approach or ambiguous count ends the maneuver. A deadline never
credits travel. Check `circuits`, `last_crossing`, `rear`, `zero_since` and
`phase` separately. Use fresh `ready` after release.

## Live path

```mermaid
flowchart LR
  A[Station exposures] --> P[Registered rear and clear grid]
  P --> T[Live pose and prediction]
  E[Paired meters and signed rail] --> M[Motion supervision]
  T --> M
  M --> W[Neutral owner and dispatch deadline]
  W --> B[Bridge and independent Uno watchdog]
  P --> C[Ordered crossings]
  E --> H[Ordered electrical response]
  W -->|request boundary| H
  C --> S[Steady intervals and consecutive pair]
  H --> S
  S -->|next qualified target| M
  S --> R[Repeat, reference and park]
```

* `StationRun` collects immutable `Inputs` on the existing serialized input
  timer. The shared camera worker registers exposures outside this path.
  `Timeline` reorders the last four seconds for current estimates. Live
  prediction replays intervening requests and measured response.
* The timer can precede a ready subscription on the single-threaded
  executor. Before the snapshot, take up to one reader depth on the
  original subscriptions, ten ADC messages and five per meter, alternating
  meter sides. Use the same validation and alarm path as callbacks.
  Pair by equal scan stamps, keep the newest complete source for live
  decisions and check its age again at dispatch. Retain completed pairs
  and scans for source-ordered scoring. A later normal report cannot
  cancel a trip. A full evidence buffer faults the run.
* `Motion` owns neutral acquisition, direction-independent zero checks,
  launch, loaded travel, bounded recovery and braking. `Objective` chooses
  a single maneuver. `Controller` consults the flying study. Neither writes
  hardware. `MotorAdapter` checks the qualified voltage conversion and
  dispatch deadline on every decision. There is no saved positive demand.
* The nominal period is 50 ms. A 100 ms decision deadline, 250 ms
  electrical and renewal limits and independent watchdog protect distinct
  boundaries. A late scoring exposure never renews drive. A loaded still
  train, missing pickup evidence, unresolved load and lost writer have
  different consequences. A supported recovery retains motion history,
  spends exposure and requires re-established zero. An insufficient start
  can use a higher qualified loaded setting. Single starts never retry.
* The recorder receives bounded nonblocking datagrams. A lost row marks
  a trace incomplete. Camera and recorder workers are replaceable without
  acquiring the motor. Closing a session leaves 8.25 s for late evidence
  and decay. The measurement object contains no actuator. A new request
  starts a fresh session. Never infer continuation from a prior trace.

## Flying measurements

`Passages` uses clear observations after each launch, signed rear brackets
inside the calibrated +105 mm entry, and at most 50 ms empirical time
radius. A reversal, conflicting bracket or missing approach loses that
opportunity. The scoring delay is six seconds, extended to eight when a
milestone is overdue. The electrical cut trails the watermark by the
maximum bracket span until an edge resolves. Only events through that
edge can affect its interval. A later stop still permits earlier scoring.

`ResponseBand` runs separately on fresh observations for protection and
on source-ordered measurements for attribution. A change freezes up to
nine prior compatible scans. Voltage-only steps require the signed shift
to exceed observed variation, at least five 13.435 mV bins and half the
nominal loaded change. Require three distinct compatible scans spanning
at least 294.12 ms. This window remains unchanged with the
[faster rail filters](station-traction.md#where-the-volts-go) because
the ADC scan rate is unchanged. A transient can lose an interval without
requiring a stop. An absent or unresolved response has its own hard
deadline. Speed increases also require fresh live response and load margin.

`Study` selects from measured single-lap bounds. Three crossings yield
two consecutive intervals. A stop, missing coverage, transition,
adaptive setting or incompatible reading breaks the affected chain.
Earlier completed laps remain evidence. The pair operation
selects only the 59 row of a study file. A full study includes at least 55 and 59. The search starts at 59, advances
through admitted 64, 68 and higher steps while improving with margin,
and targets 20.000 seconds. The independent repeat follows a separate
lower setting. The descending reference uses 55. Settings label requested
drive. Electrical agreement cannot identify an actual timer count.

## Short-distance acceleration

```mermaid
sequenceDiagram
  participant R as Recorder
  participant T as Station timer
  participant C as Camera and meters
  participant W as Protected writer
  T->>R: Start indexed native capture and trace
  C->>T: Rest, rear, signed zero and paired load
  R-->>T: Fresh block levels spanning at least 0.5 s
  T->>W: One qualified launch
  loop Within observed and clear distance
    C->>T: Exposure, speed and electrical response
    T->>W: Fresh decision or brake from projected stop
  end
  W-->>T: Zero request and dispatch time
  C->>T: Measured decay, final displacement and rest
  T->>R: Release writer and retain post-trigger evidence
```

A leftward move decreases rear position. The braking rule uses the
exposure age, secant midpoint, acceleration fit, half a decision period
and measured coast time. The independent clearance calculation reserves
the speed ceiling, measured loss delay and braking spread. Loss of
visibility, excessive age or inadequate stopping room stops the move.
The closed analyzer also reports the first contiguous launch brackets
at 10, 20, 50 and 100 mm for ordinary starts with pre-trigger evidence.
Report time and position brackets even on a miss. Camera spacing and
endpoint noise can make 10 mm unresolved. Retain missed trials when
computing spread. Never retune a tolerance from the result of a trial.

## Evidence and replay

A target (`requested`) can differ from the safe proposal (`proposed`).
The adapter establishes direction and a fresh zero at measured rest.
A new zero observation after that dispatch is required before launch.
Only the final accepted writer command (`pwm` at `sent_at`) changes the
drive history and starts the launch clock. A late proposal at rest thus
spends no recovery effort. Loss after actual dispatch preserves the
watchdog tail and recovery cost. Ambiguous publication forces a new
zero on release and keeps the full persistent reservation. Station logs
`reserved_a2_s` separately from `max_feeder_a2_s`, the bounded feeder
proxy from the first dispatch including gaps and decay. Neither is a
winding measurement. `movement` requires optical progress.

The trace preserves source, receipt and processing times, the inputs seen
at each decision, signed demand, qualified request, dispatch completion,
estimated state and any diagnostic pin window. The live rail and feeder
receipt is the timer read. The `rails` and `feeds` batches use callback
completion. Each `meters` tuple records channel (0 Station, 1 far, 2 ADC),
header, DDS publication and receipt (wall ns), handler start and finish
(monotonic s), direct read and status. ADC status is a placeholder.
The header dates the host scan start for meters and the bridge report
for ADC. Neither dates an individual conversion. Use the trace offset
for comparisons. `poll`, `timer_cpu` and `gc_counts` help distinguish
scheduling from timer work. Allocation counters cannot time a collection.
Record the zero decision, writer publication, bridge cancellation,
serial write completion, first PWM-off snapshot, first near-zero packet,
observer confirmation and optical rest separately. Use the publication
as a common origin for latency comparisons. An unavailable timestamp
stays unknown. In the prior stress trials the maxima to serial completion,
near-zero packet and observer confirmation were 22.63, 85.63 and
103.10 ms respectively. None measures loaded mechanical braking.
Absent diagnostic count stays unknown. Independent transport traces use
their own timestamps. The controller does not copy video or PCM.

`--audio` uses the existing native 48 kHz mono S16_LE recording and index.
The writer sees recent block RMS when available. Accelerate and audio-enabled checks wait for
pre-trigger capture at zero. Later recording failure affects the evidence,
without becoming a traction deadline. Keep each session directory and
all trace fragments named in status. Use the source checkout with control,
drivers and perception on the Python path. Run outside the motor callback.

```sh
python3 oasis_control/scripts/measure_train.py "$id" "$root"/run-*.jsonl \
    --native "$root/$id" > "$output"
```

Omit `--native` without audio. Use a new output file per revision. Inputs
are immutable. The result records source hashes and session, computes
crossings and a batch join over sorted command and electrical events,
and can revise provisional measurements using newly available evidence.
Equal-stamp contradictions invalidate the reading. Gapped traces yield
candidate laps. Recovery or restart requires no actuator to reconstruct
results. The analyzer also emits complete paired readings and dispatched
segments. A segment without its closing edge has unknown duration.
Simulation journal restoration is confined to the simulator.

For coupled timing replay, pass ordered decoded decisions to
`train.delays.recorded(plant, decisions)`. Apply each adapter dispatch
to that same plant before requesting another sample. This preserves
source times, batches, absences and decision order. It substitutes
simulated values, including synthesized visibility, disables audio
and leaves applied count unknown. Keep fixture authority separate.
Never wrap or splice a short recording to claim a completed trial.

The audio index uses Unix nanoseconds and query spans. A session anchor
maps wall to Station monotonic seconds. The analyzer withholds alignment
above 10 ms observed residual. This check cannot bound unknown hardware
delay. Features use 128 ms windows every 32 ms, six excitation harmonics,
non-harmonic peaks and broadband levels. The first window exceeding the
pre-trigger first harmonic by 6 dB is an excitation candidate. Neither
rotation nor RPM follows from it. Velocity and acceleration are secants
with spatial-noise allowances. Coast is referenced to the last measured
pre-brake exposure, with its age reported.

## Profiles and extensions

Station reads `~/.local/state/oasis/motor01/NN/{check,motion,study}.json`
by default, where NN is 01 through 09. An explicit profile overrides the
operation file only. The owner checks `equipment.json`, `NN/limits.json`
and the durable debit independently. Match its motor
to `--motor`. Reuse calibration only for the same
geometry, equipment and conditions. Keep the identity and measured limits
of each motor separate. See [the field audit](motor01-commissioning.md)
and [validation results](train-lab-validation.md).

| Admission evidence | Needed when | Establish or recheck |
|---|---|---|
| Motor, direction, wiring, measured polarity and gain, loss to inactive and independent cutoff | All power | Establish on protected load, repeat after changes. Verify identity and protection available each run. |
| Route, stopping room, thermal headroom and remaining budget | All power | Current per run. Unresolved containment, obstruction or **3 foot failure** risk stays stopped. |
| `counts`, `start`, `max_volts`, `max_amps`, `suspect_a`, `breakaway`, `exposure`, `seconds`, `max_a2_s` | Check and subsequent powered modes | A protected check, drive, move or accelerate can omit the learned warning only when its full duration fits stationary exposure. No automatic credit for unknown cooling. See the [profile contract](motor01-commissioning.md#evidence-and-reservations). |
| Sole owner, neutral pad, no latch, endpoint, paired meters, signed rail, visible rest | Powered acquisition | Check on admission. Supervise feedback, stop, ownership and scheduling continuously. |
| `mode: motion`, optional `starts` for selectable launch counts | Simple motion and acceleration | Each selected launch independently qualified. Drive and return need no study ladder. |
| `circuit[count] = [minimum, maximum, delay]` in seconds | Lap only | Include standing start and rolling return, maximum under twice minimum. Validate delivery bound and clear overrun. |
| `position[count]` with `delay`, `loss`, `max_speed`, `visible_to`, `clear_to`, `tolerance`, `acceleration`, `drift`, `brake`, `coast_spread`, `verify` | Move or accelerate | Measure rear limits in mm, speed in mm/s, relative drift and time constants in seconds. Revalidate after layout or load changes. |
| `speeds`, `acceleration`, `drift` and `parking` including approach, crawl, brake, spread, goal, tolerance, verification, approach duration and through permission | Lap, park, pair and study | Measure loaded rolling and stopping distribution. Synthetic crawl 38 has no physical qualification. |
| `ladder` rows of count, minimum and maximum seconds, peak A margin | Pair and study | A pair needs the 59 row. Only a study requires explicit `loaded` and `retry_budget`. A pair defaults to its launch drive with powered retries disabled. |
| Audio clock, calibration and trace completeness | Analysis, plus pre-trigger for acceleration and audio-enabled checks | Check per session. Correct late evidence separately. |

For another experiment choose the observations needed on each live tick,
return a proposal through the same supervisor and writer, and put any
closed calculation next to replay. Add a known physical or synthetic
reference and compare results after reordered delivery and release.
Do not add motor-specific branches to the supervisor.
