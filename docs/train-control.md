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
./motor01 observe 30 --audio
./motor01 lap --preview
./motor01 lap 3 --preview
./motor01 drive 5 --pwm 59 --preview
./motor01 move 20 --preview
./motor01 return --preview
./motor01 park --preview
./motor01 accelerate 50 --preview
./motor01 study --motor 02 --audio --preview
./motor01 check --profile /path/to/measured.json --preview
```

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
| check | One bounded start with an optional lower rolling test after confirmed motion and settled response. End at observed return or report the limiting condition. |
| return | After launch and a clear view, witness forward motion on re-entry. Seeing the first pixels is insufficient. |
| lap N | Default one. Start at measured rest. After departure require a clear pair and a resolved leftward bracket beyond the starting rear by twice the optical noise. Require each elapsed interval in the qualified single-circuit envelope. Stop at the Nth resolved passage. |
| drive | Hold a qualified start setting for the specified seconds from the first positive decision. Stop at the first tick reaching the duration. Report unresolved response separately. |
| move, accelerate | Stop from visual feedback. Verify zero, rest and displacement within the tolerance after reserving both endpoint errors. Accelerate also requires native pre-trigger evidence. |
| park | Approach with the measured braking profile and verify the rear within the goal band at rest on measured zero. |
| study | Score steady pairs, select the next admitted setting, separate and repeat the fastest, take the descending reference, then verify park. |

A circuit objective begins at rest. A flying interval runs between two matched
passes of the fixed +40 mm plane at one settled setting. Crossing either
plane authorizes no claim of parking. The train can travel beyond the finish
during the ordering window, dispatch and coast. Reserve a clear through
route. A missing bracket or an ambiguous count ends without credit.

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
four 73.53 ms filter constants. A transient can lose an interval without
requiring a stop. An absent or unresolved response has its own hard
deadline. Speed increases also require fresh live response and load margin.

`Study` selects from measured single-lap bounds. Three crossings yield
two consecutive intervals. A stop, missing coverage, transition,
adaptive setting or incompatible reading breaks the affected chain.
Earlier completed laps remain evidence. The search starts at 59, advances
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
Report time and position brackets even on a miss. Camera spacing and
endpoint noise can make 10 mm unresolved. Retain missed trials when
computing spread. Never retune a tolerance from the result of a trial.

## Evidence and replay

The trace preserves source, receipt and processing times, the inputs seen
at each decision, signed demand, qualified request, dispatch completion,
estimated state and any diagnostic pin window. For rail and feeder samples
the adapter receipt is the timer read. A ROS dispatch is separate from
serial delivery, actual PWM, measured rail response and witnessed travel.
Absent diagnostic count stays unknown. Independent transport traces use
their own timestamps. The controller does not copy video or PCM.

`--audio` uses the existing native 48 kHz mono S16_LE recording and index.
The writer sees recent block RMS when available. Accelerate waits for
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
results. Simulation journal restoration is confined to the simulator.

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
path. Match its motor to `--motor`. Reuse calibration only for the same
geometry, equipment and conditions. Keep the identity and measured limits
of each motor separate. See [the field audit](motor01-commissioning.md)
and [validation results](train-lab-validation.md).

| Admission evidence | Needed when | Establish or recheck |
|---|---|---|
| Motor, direction, wiring, measured polarity and gain, loss to inactive and independent cutoff | All power | Establish on protected load, repeat after changes. Verify identity and protection available each run. |
| Route, stopping room, thermal headroom and remaining budget | All power | Current per run. Unresolved containment, obstruction or **3 foot failure** risk stays stopped. |
| `counts`, `start`, `max_volts`, `max_amps`, `suspect_a`, `breakaway`, `exposure`, `seconds`, `max_a2_s` | Check and subsequent powered modes | Measure per load and cooling condition. Enforce current, duration, stall and exposure during operation. |
| Sole owner, neutral pad, no latch, endpoint, paired meters, signed rail, visible rest | Powered acquisition | Check on admission. Supervise feedback, stop, ownership and scheduling continuously. |
| `mode: motion`, optional `starts` for selectable launch counts | Simple motion and acceleration | Each selected launch independently qualified. Drive and return need no study ladder. |
| `circuit[count] = [minimum, maximum, delay]` in seconds | Lap only | Include standing start and rolling return, maximum under twice minimum. Validate delivery bound and clear overrun. |
| `position[count]` with `delay`, `loss`, `max_speed`, `visible_to`, `clear_to`, `tolerance`, `acceleration`, `drift`, `brake`, `coast_spread`, `verify` | Move or accelerate | Measure rear limits in mm, speed in mm/s, relative drift and time constants in seconds. Revalidate after layout or load changes. |
| `speeds`, `acceleration`, `drift` and `parking` including approach, crawl, brake, spread, goal, tolerance, verification, approach duration and through permission | Park and study | Measure loaded rolling and stopping distribution. Synthetic crawl 38 has no physical qualification. |
| `loaded`, `retry_budget` and `ladder` rows of count, minimum and maximum seconds, peak A margin | Study | Qualify each drive and recovery. Optical accuracy and electrical coverage govern individual scores. |
| Audio clock, calibration and trace completeness | Analysis, plus pre-trigger for acceleration | Check per session. Correct late evidence separately. |

For another experiment choose the observations needed on each live tick,
return a proposal through the same supervisor and writer, and put any
closed calculation next to replay. Add a known physical or synthetic
reference and compare results after reordered delivery and release.
Do not add motor-specific branches to the supervisor.
