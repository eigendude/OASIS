# Supervised Station operation

The Station conductor owns the railway. The Mac submits requests. Check
the active control release and its installed route index before using it.
An unpacked overlay, a successful preview or an old recording grants no
permission to move. Installation is a separate maintenance operation.

## Attended local direction commissioning

Motor 01 uses the resident owner and the same controller, equipment,
lighting, stop channel, independent limits and fleet claim as a drive.
Forward remains the default. Neither a negative magnitude nor reversing
a positive voltage lookup selects reverse. There is no commissioned
loaded reverse voltage, count or continuous range. Ordinary reverse,
ambiguous flags, programs, speed, laps, ambient mode and duration overrides
are ineligible. Keep the forward speed models and partitions unchanged.

The only experimental pair uses a single PWM publication at D5 count 59
and a 150 ms withdrawal target. Station starts its monotonic timer before
dispatch and checks on owner ticks. A delayed return cannot restart it.
Keep the UTC issue, D4, Timer0, tap, exposure and zero epochs for alignment.
Read `pulse_timing` for issue, return, cutoff and withdrawal in Station
monotonic ns. Its signed rail samples and first confirmed zero are UTC ns.
The applied duration remains unknown without the electrical edges.
The serial age gate and the 250 ms MCU expiry from the last accepted frame
are separate protections. None bounds stopping distance. Before a trial,
establish attendance and test B independently with traction isolated.
For the intact LEGO breaks use the [traction-disabled procedure](station-traction.md#routine-lego-feed-connectors)
with Station running. Leave B latched through restoration and monitor
the actual controller reports and both feeders. Prompt for one physical
step at a time in Codex. Verify observable changes directly. Garrett accepts the
physical connection by seating the bricks. Ask only about unresolved
conditions outside the available observations.
Resolve any stop, incident or unknown clearance with the operator.
Validate both axle positions and the entire powered and stopping envelope
in the calibrated Station view. An eligible preview alone cannot do this.
Inspect without moving using

```
train.sh preview-drive --reverse --pwm 59 --pulse-ms 150 --commissioning
train.sh preview-drive --pwm 59 --pulse-ms 150 --commissioning
```

Only for an authorized, physically bounded and attended trial, replace
`preview-drive` with `drive` and append `--attended`. Never use an
automatic stepping or retry loop. To inspect normal eligibility use
`train.sh preview-drive --reverse --voltage 2.6 --pulse-ms 150`.
An unsupported point must stay blocked. A future calibrated entry in
`train/jog.py` also requires corresponding Mac identity and evidence
validation before enabling it. The trial flag never promotes a point.

On the flat bridge use `view.contact.s_m` for local commissioning. Its
origin is the J0 joint sleeper center. Positive chainage points left.
The measurement is the rail contact below the rightmost wheel, in metres.
The near metal seam at J1 is 4 mm to the right of the sleeper center.
The full Station grid, raw intrinsics and surveyed T0 transform are paired
in `train/contact.json`. The console checks the same file by digest.
Historical parking and return programs retain their separate calibration.
A missing or ambiguous direct contact cannot be replaced by a prediction.

The observer checks 24 upper corners and the signed brightness transitions
of each corner. It locates the two stripe boundaries, a falling panel end,
the two grab bar caps and the recessed grip. The upper stripe gives side
depth. An oblique red grille can corroborate a weak upper edge. Competing
striped ends veto a fix. See Train/Dynamics/20261228T233733Z for the
native frames, withheld contacts, artificial occlusions and placement
uncertainty. The position is direct. The five-frame conditional fit only
contributes uncertainty. Its shared calibration is identified by the
registration digest. Absolute covariance remains unresolved.

The supported contact interval is 112 to 304 mm. At both ends charge
the historical noise floor converted by the larger 1.275725 scale or
three conditional fit standard deviations, whichever is greater. Add
the hand placement estimate and the larger of the worst omitted-stop
and validation deviations. Keep the archival motion scenarios below
at that same larger scale as a stress test. This conversion has no
authority as a physical maximum. The direct contact uses the new
projection only. Review the actual start, exposure ages and complete
vehicle envelope. A successful trial carries its registration, T0 origin
and rest in millimetres, signed T0 displacement and independent fresh
post-zero rest exposures. Never interpret a T0 endpoint as a parking
stripe. The last firmware zero may be newer than the latest image.
Within the existing two-second terminal check, validate each T0 contact
and wait for the first strictly post-zero exposure before collecting
rest evidence. Keep the same zero epoch, 200 ms age and gap limits,
continuous rest and independent position check. An unresolved result
ends the attempt.

For historical replay the rear stripe coordinate x increases right. Local signed motion uses
x_start − x, in the panel plane. Positive is forward. The same physical
rear stays the reference. T0 progress uses unwrapped chainage with reverse
decreasing through J0. Do not substitute local x for axle chainage.
The local stripe is calibrated from −25 through +105 mm. The experiment
adapts to a fresh observed position. Inspect `feasibility` for the measured
stripe, conditional fit sigma, directional distance and limiting margin.
Distances in the Station calculation use panel mm unless marked track,
chainage, axle, projection, overhang or model. Negative margin refuses.
Unknown clearance or a null bound needs review even with positive margin.
Alternatives only describe geometry. They never dispatch a second request.

For the 59 trial, charge each endpoint the larger of 2 mm and three
conditional fit standard deviations. Keep shared registration error
unresolved. Carry both the legacy stripe fit and the independent print
projection as sensitivity cases. Use the [active survey](coordinates.md)
and the 160 mm tracking chord plus five studs
(40 mm) at each end. The exterior model spans −34 to +192 mm relative
to the rear contact, including couplers. The four `axle_model_mm` entries
use offsets of 0, 48, 124 and 148 mm, distinct from the tracking chord.
Inspect the actual axle positions, couplers and complete sweep.
Require the whole sweep inside the contiguous level straight through J1.
The closing curve and the J4 descent still limit travel. Keep J50–55
excluded. The old J1 downhill exclusion is obsolete.

On the December bridge the previous panel map fails the full-board
registration check. Require fresh independent endpoint and ambiguity
validation, fit the current map and update its survey pairing before
using a local pulse or parking measurement. Keep legacy rear and exit
diagnostics separate from direct authority. Board visibility alone
cannot establish a stripe position. A native side observation in T0
cannot substitute for a missing local stripe.

The rightward sensitivity uses the ten historical Motor 01 right rear
stops, up to 121.124 mm/s and 5.981 mm zero to rest. Forward uses
eleven count-59 observations up to 183.591 mm/s and 23.586 mm dispatch
to rest. The calculations stress speed by 1.50 and 1.25 respectively,
with squared coast factors at constant deceleration. These are engineering
scenarios, with greater stress for the unmatched reverse startup. They
are neither confidence intervals nor loaded limits. Inputs are under
`RollingStock/01/historical` in `legacy-stops.csv` and `braking.csv`.
Use the entire 250 ms firmware case plus 3 ms timer sensitivity even
for a shorter target. Before the frame starts there must be verified
rest. A camera delay up to 200 ms may hide the pulse. No optical
intervention or timed operator response is credited against the reserve.
An electrical fault can invalidate this model. Keep the independent
protections and the physical stop authority in place.

The owner acquires at zero, verifies fresh D5, tap and direct rest
evidence, selects D4, checks a later full aperture and re-establishes rest.
A new decision bound to this selection can request one nonzero write.
Reverse requires D4 high and signed negative Timer0 interpretation, A3
blue active, A4 green inactive and green minus blue negative. Forward
requires the opposite. Raw and filtered branch RMS and signed power
limits retain their wiring conventions. A pulse cannot establish a full
sustained-power window by itself. The owner keeps checking during the
one-second withdrawal tail. Direct exposures must resolve intermediate
motion and over 10 mm net progress, followed by electrical zero and a
stable endpoint. The worker independently confirms rest. The legacy
park.json field records that local endpoint only. No return is attempted.

The owner journal is mandatory for a local pulse. Preserve its original
source stamps, paired readings, validity and calibration alongside the
request, reservation, terminal zero and outcome. Keep the claim through
verified withdrawal and evidence closure, then use `train.sh attach`.
Retain ambiguous outcomes and inspect the latch. Never clear B remotely.
After reverse a fixed forward drive also requires a new direction
transition. Away from the stripe two independent exact color rest
windows must share a publisher and overlapping camera with no resolved
drift across D4 selection. Always reacquire after zero. A prior stop alone
cannot grant motion. Signed T0 progress and rest can be replayed through
J0 in either direction. Distributed reverse and offsite pulses require
separate loaded, grade, observation and coast validation. Other routes
require prior forward selection. Reverse orbits and J50–55 traversal
remain excluded. The [Station return](station-return.md) checks both
directions but currently has no commissioned moving profile.

### Diagnosing a refused local preview

If Station refuses the plan before returning its view, the client can
still report geometry from the earlier passive survey. The result keeps
the refusal and stays ineligible. Inspect the exposure time and age.
Do not release a stop for a preview. While the car is at rest a longer
exposure interval can still give a direct measurement at the same pixel.
This requires a new full edge search, the original stripe and matching
side detail with a separated score against competing reflections. No
sample is inserted between exposures. The age and gap limits still apply.

### Readiness for a local pulse

After lighting setup and before booking, the resident passively samples
the existing owner for up to three seconds. Each sample requires idle
neutral control, the same owner generation, controller and unpowered
direction, fresh taps, firmware zero and checked meter pairs. Both
camera streams, the conductor and all six electrical readers must
advance across a window spanning at least 500 ms of exposures. A stale
image, missing progress or slow tick breaks that window. An interlock,
lost zero, changed writer or invalid electrical sample ends admission.
A local preview can perform the same passive wait.

The owner timestamps conductor publication on return from publish,
before counting publishers. Preview takes a bounded second intake of
the same optical queue before screening the start. Neither step
changes exposure time. Stationary motion admission accepts an original exposure
age from zero through 225 ms inclusive. This includes the local preview,
passive preflight, final reservation check, dispatch validation and
unpowered local direction rechecks through the decision to issue. Compare
the integer exposure and assessment stamps on Station. A new frame must
advance the source clock. A subsequent check of an existing frame uses
its original stamp. The 200 ms inter-exposure gap, in-motion age and
withdrawal and terminal rest protections remain independent. The 215 ms conductor limit and independent CameraInfo
progress and single-publisher checks still apply. Only the fresh plan
and fresh stop channel after storage and console acceptance can pass
the final challenge. That challenge runs once within 100 ms. The owner
then separately checks the launch, rest and live interlocks.

Inspect `source_evidence` on preview and the ticket's
`admission-<request>.json` on Station after closure. The latter records
the passive samples, preparation and final check when reached. The
worker keeps them outside the challenge and writes them only after
the experiment exits. Loss of that diagnostic file cannot establish
dispatch or withdrawal. Use the authoritative ticket and owner journal.
Each electrical GID identifies the last received sample. Counts come
from the original readers. Camera counts are image then CameraInfo at
the metadata callback. Conductor publication is local with no
subscriber receipt. Keep its qualified monotonic time separate from
its latest attempted publication. Source, publish, receipt and owner
timestamps are Unix ns. Periods and `*_mono` values use Station
monotonic seconds. Owner counters are monotonic ns, thread CPU ns,
voluntary and involuntary switches, block input and output, and major
faults where available. Collection intervals are a bounded history
and can overlap across replies. Block counts describe live Python
allocations. An active diagnostic subscriber or even participant
discovery can perturb timing. Do not create a new ROS reader while
launching or repeat a refused request.

## Speed regulation

See [attended velocity regulation](station-velocity.md) for selection,
measurement timing, separate coast and parking outcomes, and acceptance.
`train.sh configuration` inspects the installed assembly.
`train.sh preview-drive --speed 0.5` checks a target in metres per second.
Fixed-count behavior below applies to PWM and voltage requests.

## Ordinary resident driving

Use `train.sh` from the Mac Bash prompt. The launcher in
`~/Documents/workflow` calls the installed `~/.local/bin/train` client.
`train.sh preview-drive --voltage 5.5` is
passive and returns the selected count, expected rail indication, route,
live admission data and any blocker. Only `ready: true` describes an
eligible preview. Every launch checks again. A preview cannot request ownership or command the motor.

| Request | Mac command |
| --- | --- |
| Choose the nearest enabled PWM to a voltage in 4.749–5.530 V | `td 5.23` |
| Drive at 5.5 V | `train.sh drive --voltage 5.5 --attended` |
| Drive at PWM 118 until stopped or expired | `train.sh drive --pwm 118 --attended` |
| Drive for five minutes | `train.sh drive --seconds 300 --attended` |
| Drive ten laps at 118 | `train.sh drive --pwm 118 --laps 10 --attended` |
| Inspect a stationary return | `train.sh preview-station` |
| Autonomous return from rest | `train.sh station` (requires reviewed profiles for movement) |
| Return and park | `train.sh park` |
| Stop the drive in this terminal | Press Ctrl+C once and watch for verified zero |
| Withdraw immediately from another terminal | `train.sh stop` |
| Read the current owner | `train.sh status` |
| Check live optical reception on the Mac without driving | `train.sh optical-check` |
| Read the latest closed request and any saved location | `train.sh last` |

Omitting the speed selects the lowest enabled count. Use one speed
selector and at most one goal. Seconds run from entry to the fixed count.
At that time request return at the next supported passage. Laps count
complete intervals between bracketed crossings at that count. Acceleration,
anchor and parking add travel. After verified movement at PWM 63 the
worker steps through the original counts with a 300 ms hold after each
firmware confirmation. No intermediate lap is required. At 106 the
holds total 2.7 s and at 118 they total 3.6 s, plus confirmation and
dispatch time. The stall check spans steps. The first progress deadline
and minimum circuit interval run from verified movement. Only a crossing
at settled cruise can anchor the first timed lap.
At 118 the return uses one supported crossing
each at 114 and 89 before the final 63 approach. Lower settings use
the early return to 63. A park during the origin hold cancels departure.
With no goal, no lap counter or acquisition timer ends circulation.
Each crossing refreshes the progress check only. The resident decision,
short command lease, DualSense channel and firmware watchdog still have
their own deadlines.

An attended `drive` can start anywhere on the circuit. Preview reports
`departure_view` as visible, exit, occupied without a rear fix, or clear.
The worker checks again at verified zero. It needs a live, consistent
view over the normal rest window. A visible rear must be stationary.
A clear or partly occupied image without a rear measurement establishes
neither position nor rest. The operator supervises the whole circuit.

For fixed voltage and PWM, a stable Station rear at or above +15 mm
uses the local departure test. For clear, occupied without a rear fix or
exit views, the existing tracker supplies the origin. Preview arms its
compact final evidence stream. A cold reader may still be warming up.
Preview reports the current optical estimate and either a candidate
origin or the outstanding optical check. Readiness covers preflight only.
The worker establishes rest anew during the four-second origin leg.
No positive setting is allowed until this succeeds.

If a drive needs distributed evidence, a known tracker conflict blocks
preflight before ownership. Inspect `last_fusion_conflict` in
`train.sh status` for the reason, callback time and any recovery time
in Unix nanoseconds. The idle reader discards the conflicting history.
Recovery needs two discovery checks of the same unique track and status
writers, fresh matching queries spanning the 750 ms support-loss interval
and new optical support. Any conflicting observation restarts that check.
Recovery is disabled during a session. It never clears the E-stop,
retries a request or supplies the next drive's rest or motion proof.

One exact registered color camera must supply continuous rest over at
least 850 ms at verified zero. Check the same spread, drift, gap, fused
support and agreement as for T0 origins. A second view can veto a bad
position. A gap alone in that second view cannot supply or invalidate
the first camera's rest. The drive needs no prior winding count,
specified origin, experimental recorder or research files. Program and
speed trial admission still require their original winding and two views.

Start at PWM 63. Within the original one second from the departure
decision, require three or more post-confirmation exposures from one
camera and over 10 mm forward travel. For distributed evidence, require
forward advance in the raw and corrected positions beyond the endpoint
and delay allowances, with an intermediate advance and consistent
forward tracking. Neither a handoff, prediction, registration adjustment
nor a moving electrical signal can prove travel. Changes of writer,
conflicting observations or reversal withdraw. Short gaps consume the
same deadline. Failure to establish movement withdraws without a search
lap or a retry. A pending park skips acceleration after verified travel.

The exact reader is temporary. Only the existing compact position feed
is needed for the ongoing display. The first partial Station crossing can
occur before a full lap interval. A direct bracket through a ramp step
or before cruise settling counts only for progress. The earliest bracket
bound starts the next passage deadline and the latest bound limits how
soon another circuit can arrive. Keep the 26 s budget at 118, including
the ramp before the first passage. No step, gap or camera change restarts
that budget. A complete counted interval needs two supported crossings
at settled cruise. A visible stall or electrical trip still withdraws.
Outside Station's view after departure, continuous visual stall detection
is unavailable. Use B immediately if movement fails.

The monotonic session clock starts at owner acquisition. Station's Aux
helper bounds one lighting hold to 3,600 s. Keeping the existing 180 s
setup and cleanup margin leaves at most 3,420 s for a resident drive,
including acceleration and return. Equipment constraints can shorten
that window. A separate selected-count deadline applies only when an
installation restricts that dwell. Whichever expires first withdraws
even if a goal or park remains unfinished. The owner reserves one second
plus dispatch for session withdrawal and one lease plus dispatch for
dwell withdrawal. No automatic restart follows any withdrawal.

Check electrical zero and released ownership separately from parked
rest. The status field `cruise` remains the controller's Y mode. For
resident driving inspect `drive`, `phase`, `lap_count`, `elapsed_s`,
`volts`, `speed_m_s`, `remaining_s`, `fault` and `reason`. Speed is
the last complete cruise lap mean over the nominal 9.909238597 m
circuit. It remains absent until two crossings support an interval.
Only the latest interval travels in drive status. The optional owner
journal can contain gaps. Inspect diagnostic_loss and diagnostic_error.
Closed results can remain visible. Use `train.sh doctor` for a passive
check of ordinary 5 V admission, Aux, outstanding records and participating
maintenance locks. This check grants no authority.

### Electrical protection and load evidence

The [feeder and window checks](../oasis_control/oasis_control/train/protection.py)
accept the installed limits. Keep the original dual-feed Motor 01 screens
in its [profile](../oasis_control/oasis_control/train/drive_profile.py).
Require operation version 3. Both stops and policy carry the
[IRMS contract](station-measurements.md#historical-current-evidence).
Each raw or filtered branch trips at 0.175 A. Independently, the arithmetic
mean of 15 successive raw sums trips at 0.175 A across count changes
within the one-second history. The signed-power screen checks the whole
history with at least 0.9 s support against −0.15 W. These are empirical
screens for concentrated load, distributed load and possible loss of
pickup. They have different failure modes. See the Motor 01 fixed PWM
study METHODS in Train, [traction wiring](station-traction.md) and
[meter support](station-measurements.md). Absolute motor heating,
contact capacity and stall current remain unresolved.

The [load comparison](../oasis_control/oasis_control/train/load.py)
requires declared motor identities, consist, load condition, calibration,
direction, PWM, section, grade and curvature. Supply supported windows
and speed and acceleration tolerances appropriate to the measurement.
It excludes the query session and gives equal weight to each remaining
session. Between-session scatter retains branch and signed-power
covariance. Missing overlap yields no reference. Do not transfer a single
boxcar baseline to other trains. Body motion cannot clear a motor fault.
An unpowered or stalled motor can move with the train. Distinguishing
slip from binding needs wheel or axle measurements. Protecting individual
motors requires local sensing and independent interruption appropriate
to each motor and contact path.

Use motion_context only with distinct direct exposures, explicit identity,
unwrapped position, delivery clocks and allowances including common
errors. No observation, prediction, estimate or missing context can
suppress an electrical trip. Neither model runs on the control path.

A closed request with a failure prints electrical context on stderr
during monitoring and on `train.sh last`. The reader checks identity and
sequence in a bounded tail of the original journal. Replay stops at the
first matching trigger in the earlier replies. A later batch at withdrawal
can change the mean. Keep it in the before-cut summary separately.
The first post-cut pairs can still integrate pre-cut current. Use the
independent zero scan for withdrawal. Live console values are filtered
indications alongside the last observed firmware count.

### Optical context for a failed drive

The installed Mac console starts a separate, optional ROS listener during
resident monitoring. It reads the existing boxcar track, optical status
and retained reliable survey from the tracker in `T0`. It never subscribes to images, issues commands
or participates in admission, renewal, protection or release. The staged
listener uses the checkout's OASIS environment. To select another installed
ROS overlay, set `OASIS_TRAIN_ROS_SETUP` to its absolute setup.bash path
before running the client. Check reception with `train.sh optical-check`.

After a failure or protective stop, look for the rear contact estimate on
stderr. The offset is relative to the recorded Station withdrawal command.
A negative offset precedes withdrawal by the indicated host timestamps.
This comparison has unresolved cross-host timing error. Withdrawal,
electrical onset, first mechanical trouble and physical rest can all differ.

The listener joins the track and its observation status at identical query
stamps. The nearest supported query must be at most 100 ms before withdrawal,
with visual support at most 250 ms old and no later conflicting or lost
status. The console labels older supported estimates separately, up to
two seconds back. A later estimate needs a new observation after withdrawal.
The renderer can predict through gaps. This report never extrapolates a
position through missing coverage. Survey labels use the current 78-piece
layout. Camera names identify contributions to the estimate.

On this Mac, `train.sh last` retains the Station JSON on stdout and adds
matching optical context on stderr. When evidence exists, the file
`~/.local/state/oasis/train-console/locations/<session>.json` includes
two seconds of approach and up to one second after withdrawal, limited to
the recorded session and available samples. It retains the source times,
view mask, velocity and conditional position and velocity covariance. No video is collected.
An earlier run without a listener cannot be reconstructed from a current
pose. Lost SSH contact can also leave no terminal record for the listener.

### Maintenance exclusion

The Mac client coordinates maintenance exclusion on Station, MegaPegasus
and Home Assistant from claim through verified closure. Other cameras,
HUDs and archive hosts are outside ordinary driving. Install with
`install-client.sh NEW_ABSOLUTE_DIRECTORY /absolute/path/to/agents/scripts`.
The optional second directory supplies the matching fleet coordinator
and marker reference. With no coordinator only the older operations and
passive preview are available. A lost monitor leaves the reservation,
claim and original ID intact. Use `train.sh attach` for that ID.
After a terminal result the Mac reports the protective stop separately
from fleet release. On a busy lock (exit 75), it retries closure of the
same ID twice, after one and two seconds. Each attempt verifies Station
closure again. It never launches motion. If release remains unconfirmed,
the console retains the ID for `train.sh attach`. A partial
claim before submission can be reconciled with
`train.sh cancel-unsubmitted`. The coordinator checks the exact ID,
verifies no ticket or active session, and releases matching claims only.
A ticket requires `train.sh attach` instead. Never remove an unresolved claim.
If a passive status request times out, the monitor reports live state
unknown and continues following the same ticket. It never reuses old
measurements. Only explicit Ctrl+C requests cancellation on this channel.
The Mac supplies no renewals.
Stop, park and status remain independent.
Use DualSense B for emergencies. Chat delivery has no latency guarantee.

### Existing ambient light

Add `--ambient` to both `train.sh preview-drive` and `train.sh drive`
to leave room lighting untouched. The operation key carries the suffix
`-ambient` and the drive digest binds the choice through owner admission.
The resident starts no light helper and records `aux.result=not_requested`.
This says nothing about actual illumination. Verify room state separately.
Default drives and ordinary laps retain their existing Aux policies.
The session bound, approach, passage checks and withdrawal are unchanged.

### Motor 01 cruise installation

The signed A4 minus A3 calibration in `train/cruise.py` is the rounded
median of loaded interval means from the Motor 01 ledger, column
`H27_rail_V`, SHA-256
`c0a07d2f3a51f3e66ed9001815f7205f158df0369066d08b28514e71fcf816e2`.
The 102–118 subset stops at the highest setting from a block with
verified automatic parking. Each differential stop retains its reviewed
upper screen. This is fixed PWM. Supply, moving pickup voltage and
feeder RMS differ from that indication. Neither the measurements nor
the 420 s recording ceiling rate the motor for continuous use.

Ordinary driving uses `train/drive_profile.py` for the reviewed Motor 01
equipment and calibration hashes, electrical and optical protections,
departure and parking settings. The resident and owner reconstruct the
same controls and verify the digest. Neither reads a research itinerary
or route manifest for driving. The owner requires the matching resident
worker and maintenance claim. The fixed-count command goes through the
normal lease, timer confirmation, feedback and withdrawal checks.
A disagreement can stop the train. No loop adjusts PWM to chase voltage.

An attended drive has no research certification prerequisite.
`endurance: unknown` means the load has no established thermal rating
on file. It grants no extra time and makes no claim about motor or
pickup temperature. A ready preview describes live admission only.
Station monitors the driver flags and both feeders. It cannot measure
winding or contact temperature. Keep operator supervision throughout.
Withdraw on a known physical fault. Do not use lap times or the Aux
deadline as evidence of endurance.

Any installed restrictions remain binding. In addition to the equipment
inventory, Station honors an optional read-only `cruise.json` bound
to the historical configuration digest `template`. An installed
`traction_duty` record identifies the configuration, motor and contact
evidence, permitted `pwm` counts, and `motor_s` and `contacts_s` bounds.
Only a documented continuous rating can use the literal `continuous`.
Earlier installation records can also restrict session duration,
dwell and PWM. Station ignores the retired cumulative `budget_s` field.
Missing optional records require no placeholder. Invalid or conflicting
equipment restrictions block driving.

Driving has no lifetime exposure budget. Preview and admission check
current settings and ownership without reading archived reservations.
The session maximum plus one second in `reserved_s` identifies the
authorized window for that operation. It measures neither elapsed
traction nor remaining lifetime. An unresolved `operation.pending`
still blocks a new start. Keep earlier records intact. Update Station and
the Mac client together while idle because the limits digest has changed.

Camera markers alone cannot identify a motor or verify repairs.

## Resident PWM programs

Use `train.sh preview-program FILE` on the Mac. Review the expanded
counts, dwell times, rear planes, ceiling, duration, digest and admission.
For one authorized departure use `train.sh program FILE --attended`.
`train.sh stop` withdraws immediately. B retains priority. `train.sh park`
requests a controlled return. Never resubmit a lost reply. Use
`train.sh attach`. For instrumented acquisitions pair `--retain-claim` with
`--recorder-socket PATH`. After evidence closure run `train.sh attach`
to verify and release the same request.

Use a private Mac Unix socket and a fresh capture directory. The Mac helper
`observer/oasis_control/cli/record_v3.py DIR SOCKET SECONDS` takes the
passive preview from DIR/preview.json. The main recorder publishes
DIR/progress.json by replacement, with pid, monotonic_ns, counts, publishers,
steady receipt ns by topic key and v3 as [source sequence, SHA-256 hex of
the stripped payload]. Flush data before publishing progress. Give both
recorders enough time to cover preflight, the complete preview and closure.
The helper writes v3.txt.gz and two identity-bound proofs in recorder.jsonl.
Create DIR/STOP after withdrawal and check relay-end.json and the merged
sequence before claiming complete evidence.

The console checks both recordings after the fleet claim and before
submitting to Station. The second check precedes the one-time challenge
response. A recorder has veto only. It supplies no profile or motor data.
A pre-submission refusal follows the verified unsubmitted cancellation
path. A challenge refusal leaves the ID for closure review. Preserve
all evidence, including failed starts. Lost recording after launch
cannot alter a command or authorize a retry.

A file contains one JSON object, for example

```json
{"seed":31,"end":"park","steps":[
  {"op":"hold","pwm":81,"ms":1700},
  {"op":"ramp","to":94,"n":4,"ms":550},
  {"op":"stairs","levels":[98,94,90],"ms":780},
  {"op":"prbs","levels":[90,98],"n":8,"ms":630},
  {"op":"random","levels":[87,94,102],"n":7,"ms":910},
  {"op":"step","pwm":94,"ms":1300,"until_mm":40}
]}
```

The Station client expands the file once before submission. The installed
resident and owner independently reconstruct the exact visits from the
ticket. The seed is an unsigned 32-bit integer. Random draws are uniform
with replacement using Python Random.choice. A ramp uses n rounded,
equally spaced levels from the preceding count, excluding its initial
value. Each level lasts 400–65535 ms. Consecutive identical counts share
timer support. The 400 ms minimum leaves more than one 250 ms lease even
after a 100 ms late decision. A missed deadline withdraws without catch-up.
The monotonic schedule starts after the existing confirmed departure
and entry ramp. Each optional until_mm waits after the dwell for a
fresh, directly bracketed Station rear crossing at 25–65 mm. This is
a local camera coordinate. It starts a new timed interval. Timed steps
preserve passage deadlines, minimum lap time and the visible stall clock.

Programs without an explicit T0 entry require a visible rested origin. A terminal coast allows the
local rear from 0 through +100 mm. Direct fixes during Motor 01 request
`a81144fad567f3a7a09f4fe17d5c24c7` continued through −106 mm. Keeping
the origin upstream of the zero plane leaves room for the same measured
10 mm advance, three frames and one-second deadline. No unseen acquisition
or extended departure clock applies. Parking programs retain +15 to +100 mm.
Off-camera tracker reports cannot establish local departure authority.
Counts are forward 63–118
subject to installed restrictions. The lowest enabled cruise ceiling
covering the peak sets the rail screen. The count at that ceiling and
its calibrated voltage are reference values only. The complete route
including startup, return and zero has at most 60 physical visits and
must fit the installed session and duty limits and local message size.
A park waits for the next supported passage and uses the existing
approach, including 114 and 89 on return from above 114. During initial
acceleration it skips further acceleration. A terminal `"end":"coast"`
cuts power after the last step and verifies electrical withdrawal.
It cannot repower, establish physical rest or guarantee a parked origin.
Use independent observations for the stopping position.

### Attended T0 experiments

A timed forward program with a terminal coast can request a distinct
registered origin. Add this member to the program JSON, substituting
the current measured rear position from the optical survey.

```json
{"entry":{"origin_mm":960,"travel_mm":0,"half_mm":0,
          "speed_mm_s":0,"tolerance_mm_s":0,"cut":0}}
```

Use `train.sh preview-program FILE` to activate the exact evidence reader
for 90 seconds. Allow discovery and the rest window, then preview again.
The g prefix in the p1 key binds all six unsigned fields to the expanded
visits. Arrival at the approach window grants no permission to actuate.
Check the production Motor 01 assembly and survey, the optical publisher,
the rear allowance and each direct camera. The resident repeats admission
at electrical zero. It needs two distinct registered color views in one
1.5 s history, each spanning at least 850 ms, with at least six samples,
no gaps over 200 ms, span at most 25 mm, absolute trend below 12 mm/s
and newest age at most 250 ms. The two-view 45 mm agreement and these
motion screens derive from the independent Motor 01 rest assessment.
Use the full range and the installed correspondence gap. Slow drift and
systematic registration error can remain. Preserve common scales in the
origin report. A changed publisher or conflicting exposure blocks use.

The exact-only tracker publishes selected peaks and corrections on
`/oasis/boxcar/optical/evidence`. Only registered color fixes enter the
worker. A provisional contribution to the fused posterior cannot provide
a fix. Keep the v3 tape separately. The joined posterior vetoes conflict
and carries conditional covariance. The Station pipeline stays live.
A clear field needs a continuous history. Occupancy needs direct local
rest. Following confirmed PWM 63, require three same-camera exposures,
net travel over 10 mm, endpoint and delayed secant sensitivity and
recent advance. Handoff cannot supply a displacement. The one-second
departure deadline remains. Thereafter require fresh direct progress
inside the existing stall interval throughout the visits.

For a flying entry set forward travel from the measured origin to a
positive distance of at most one circuit, half width in mm, trial speed
450 or 500 mm/s and a positive tolerance up to 120 mm/s. The positioning
phase starts at 68, then uses the pinned speed controller and its
confirmed dwell and slew checks. It can cross J78 into the next winding.
Use a first timed count distinct from 68. On a valid forecast the worker
tests position and speed at application, including uncertainty, the
shared term and timing sensitivity. Two direct views must be available.
A missed gate cuts to coast. Set cut to 1 for a positioning coast only.
The next standing start requires a new request from the observed rest.
No operation can use a coast prediction as proof. Controller trials
are separate from approved ordinary speeds.

### Campaign console

The Mac uses the local acquisition executable named by
`OASIS_TRAIN_CAMPAIGN_ADAPTER`. Only select a trusted research adapter.
Its four actions are preview, plan, record and learn. Each receives the
configuration and reply paths and a JSON state on stdin. A plan returns
eligibility, family, reason, profile path and SHA256, resident digest
and max_s. Record runs one matched retained program, then returns the
sealed directory path. Learn returns verified only after offline checks.
The adapter owns experiment selection, instrument checks and complete
evidence, including timestamps and eligibility. The console checks the
closure seal, matching terminal ticket, electrical zero and independent
rest before attach and replanning. It pins the configuration and adapter,
bounds max_trials to 12 and session_s to the installed Aux horizon.

Use `train.sh preview-campaign FILE`, then for an authorized session
`train.sh campaign FILE --attended`. Inspect `train.sh campaign-status`.
`train.sh stop` also interrupts between submissions. DualSense B remains
independent. No restart resumes the loop. Preserve the outstanding ID,
evidence, latch and booking after any exception. Recover the same request
before requesting new motion. An expired process journal is historical.

## Operator on the Mac

Use the installed Mac wrapper and matching Station release. It marks
both hosts and connects to `oasis-station` once. The two passive checks
are available without a source checkout.

```bash
train.sh status
train.sh prepare
```

Status is one read. Inspect present endpoint, ownership, pending work,
supervisor, B, faults, timer, volts and source ages. Session and result
fields can describe an earlier run. Prepare checks the ordinary lap against
current state. It makes no reservation, starts no recorder and stores no
approval. Every operation selects its own exact digest and previews again.
An installed route is required even with the research workspace offline.

An explicit request authorizes the bounded operation or sequence it
specifies. The operator manages physical inspection and recovery, the
condition of the railway, rolling stock, contacts, feeders, containment
and surroundings, watches the train and uses DualSense B or independent
source control as needed. Record only observations actually supplied.
Do not request verbal confirmation, checklists, gestures or evidence of
presence. This applies equally after manual driving, repositioning,
takeover, a failed start or an interruption.

For each start reconcile eligible prior bookings, check the active
release, exact route, equipment, calibration, electrical zero,
exclusive idle ownership, clear latch, fresh neutral pad and mapped B
channel. Announce the operation. Use the resident worker for ordinary
laps. It manages Aux and verifies the applicable starting view and live admission
before departure. Verify automatic parking, electrical withdrawal, rest,
ownership release, recording, booking and Aux restoration. Report results
and preserve evidence before advancing. Run one operation at a time.

An interruption ends the sequence. Preserve the cause, latch, journal
and full reservation. On a new request review the original session,
withdrawal, recovery and current state. Archive eligible interrupted
bookings exactly once without double charging. Only the operator may
deliberately clear a latched stop. Report concrete unresolved problems
and keep traction off until resolved. Never search under power, queue,
automatically retry or resume. A missing verbal report is no barrier.

| Requested command | Meaning with the reviewed Motor 01 installation |
| --- | --- |
| `train.sh lap --attended` | One departure from rest, short transition, first forward return and automatic park. Use this for “do 1 lap”. |
| `train.sh lap --pwm 59 --attended` | One physical circuit at the installed fixed count. |
| `train.sh laps 5 --attended` | Anchor then five timed flying intervals at the installed default, followed by a return and park. |
| `train.sh laps 5 --pwm 89 --attended` | Same timing definition with a reviewed acceleration sequence and an extra approach circuit. |
| `train.sh observe 3 --attended` | Three physical circuits including transition and park. This is a moving observation. Use the separate electrical observer for stationary acquisition. |
| `train.sh park` | Ask the active routine to return at the next permitted transition or passage. From idle only verify a stationary park. |
| `train.sh stop` | Cancel the pending or active local sequence. Check the resulting owner, timer and both taps. Manual control has its own release and B. |

The manifest limits counts, PWM and combinations. Omission selects the
installed default. Unsupported keys fail. `--research` on a moving request
requires the full recorder, microphone and ten-second pre-roll. A timed
run counts intervals between consecutive
qualified rear crossings after acceleration. Its anchor and final return
are additional travel. A park acknowledgement reports a request, never
completion. Check the retained Station result for actual completed
laps, verified zero, recording closure and direct parked position.
Start on the pad retains the independent **reverse checkerboard** mode.

Use B immediately for unexpected motion, loss of drive, obstruction or
danger. Use independent source control if needed. In the Mac resident
console press Ctrl+C once to request a normal stop. The existing SSH
connection carries one interrupt byte to Station. Before launch this
withholds confirmation. During a run it wakes the monitor and requests
withdrawal for that session only, including from an identified attach.
Power drops on delivery without waiting for a crossing. Allow for coasting.
Keep the terminal open through verified zero, Aux and fleet cleanup.
Use B immediately if motion continues or delivery is uncertain.

SSH loss after acceptance only ends monitoring. A plain EOF cannot request
a stop. In foreground research mode either event ends authority.
A takeover, missed renewal, fault or
lost sensing ends traction. Check Station after a communication loss. Never
treat a transport result or a timer count alone as evidence of rest.

B engagement takes priority, even for a reordered fresh report. After a
trip resolve the cause. Acknowledge only with fresh neutral after the trip
then a new B edge alone on the same mapped controller. Release to fresh
neutral again before a new command. Holding B, delayed input stamped at
or before the trip, device replacement and restarting the service cannot
supply that sequence. Never delete the marker to rearm.

### When an ordinary departure fails

A failed start ends the sequence. Leave the controls neutral while the
owner withdraws traction and verifies zero. The console exits with a
failure. A final idle result with `failure_kind=departure_no_motion`,
`protected=false`, a fresh `zero_ns` after `stop_ns` and a clear live stop
allows supervised manual recovery. Release all controls to fresh neutral
**after** withdrawal, then make a new deliberate input. Holding a trigger,
replaying an earlier report or returning to neutral alone cannot start the
train. Check the live status if the console disconnects. Keep the full
pending reservation and journal for reconciliation. There is no retry,
extra pulse or increase in PWM.

The ordinary attended client distinguishes continuous visible rest at the
origin from a reversal or a stall after travel. The owner corroborates the
typed failure against the installed departure leg, confirmed timer, direct
samples across the stall interval, current electrical limits, deadlines,
recorder and supervision. It checks queued observations too. The existing
rest spread, support and gap limits apply. A stationary start alone does
not identify an electrical or mechanical cause.

The owner releases the lease and commands zero on that decision. During
the one-second tail the same mapped stop input must remain live. In
foreground mode only, a matching status also carries console attendance.
The owner continues checking direct rest, Timer0, both taps, differential
and paired meters. Lost supervision, invalid feedback, failed withdrawal
or new motion invokes protection. B can always engage, including during
withdrawal and handoff. Even a stale B report can engage but cannot clear.
Unknown failure codes, running stalls, reversals, unconfirmed departures
and recorder-backed research withdrawals stay protective. No automatic
path clears a stop. Deploy the Station decision client and owner together.

## Station-resident lap commands

On a matched release, `train.sh lap --attended` and
`train.sh laps 5 --pwm 89 --attended` are explicit requests for one bounded
operation. The operator watches and uses B if needed. No operator gesture,
button hold, presence signal or continuing console connection is required.
Inactive controls are normal. The inherited flag records the request.
It does not measure whether someone is watching.

| Management action | Effect |
| --- | --- |
| `train.sh status` | Read the live owner. Inspect session, resident ID, leg, index, requested and programmed PWM, laps, remaining seconds, stop channel, fault, latch and evidence directory. |
| `train.sh attach` | Monitor the local outstanding request, otherwise the current or latest Station request. |
| `train.sh attach ID` | Inspect the same request from another console. A closed record needs no running owner. |
| `train.sh last` | Read the last terminal resident record, including refusals and failures. |
| `train.sh park` | Request the next reviewed return while active. The result reports acceptance only. |
| `train.sh stop` | Cancel at the serialized owner. Require a delivered reply and verified withdrawal. Lost contact leaves the outcome unknown. |

The Mac launcher and Station both reject the retired `--foreground`
option. Station requires exactly one resident ID or `--research` for
`lap` and `laps`. Only research recordings and moving observations
use SSH attendance. Never resubmit a rejected command in another mode.

The Mac saves a request ID in `~/.local/state/oasis/train-console/outstanding.json`
before connecting. A repeat with the same arguments uses that ID until a
terminal result is read. A different outstanding command requires inspection.
An explicit `--resident ID` uses a caller-managed unique key. Never allocate
another key to work around a missing reply. Use the same key or attach.
The Station record is permanent. A conflicting route with the same key fails.

The managed child handles one request at a time under `oasis_control.service`.
It checks the installed manifest, outstanding booking, generation, equipment,
local sensors, resources, origin and mapped stop path. It starts the bounded
Home Assistant light helper before final preview. A one-time automatic
challenge ties the exact session and digest to a live submission. The reply
must reach Station within 200 ms with a fresh console stamp. EOF before
commit, stale input or a concurrent stop prevents launch. This exchange
takes no operator input. A final packet in flight can commit even when its
acknowledgment is lost. Only the durable Station record settles that case.
A refusal or failure consumes its ID. There is no queue of future routes.

The worker checks the one-second incoming request age on receipt.
For driving, it durably records the reservation with prepared_ns, creates
the session directory and saves dispatch intent before challenging the
Mac. Stale setup loses the 100 s submission window. The accepted_ns in
the terminal ticket records the actual reply. There are no synchronous
writes between that reply and dispatch. Local authorization must finish
within one second of acceptance. Station checks the same reservation, claim, generation, plan,
supervisor and DualSense sources, live zero and departure view. Directory
creation and the durable dispatch intent precede this check. Preview and
run occupy separate owner ticks, each limited to 100 ms. Both must fit
inside the setup window and the checked stop path lifetime. After a
crash, a dispatch intent without a terminal ticket is unresolved. Only
the live worker can distinguish a failed final check from an attempted
send. An attempted send gives no proof of owner acceptance or motion. An expired or superseded request cannot retry. If no run was
sent, the coordinator verifies idle zero and archives the exact pending
record as `unlaunched-REQUEST_ID.json` without creating an owner directory.

The child runs the existing Operation loop. The owner verifies the child PID
using Linux Unix-socket credentials for resident starts and renewals.
The serialized writer checks each owner iteration within 100 ms.
A resident `drive` renewal for the same powered index before the parking
approach has a 200 ms send-to-write deadline. This includes holding 63
during acquisition. A command exactly at the deadline is stale. A new
index, the initial zero hold, parking, lap and research commands retain
the 100 ms dispatch deadline. Neither window changes the polling rate.
The writer checks the 250 ms lease, controller, direct electrical
feedback and route limits independently of derived publications.
Uncertainty and joint reports use an ordered queue of 32 messages.
Inspect diagnostics.dropped and diagnostics.failed for publication loss.
Research retains its relay checks and native storage admission.

Ordinary drive starts no research reader. Its optional journal buffers
256 incoming receipts and up to 8 MiB or 2,048 encoded rows. The file
writer stops logging when less than one backlog of disk remains. The
owner counts unconfirmed writes including the header. This total may
include an in-flight write at shutdown. No diagnostic can renew a command
or substitute for the terminal scan. The resident checks the matching
owner result, the post-stop firmware snapshot, decoded PWM and taps
against live idle zero and the booking. It persists this proof in
`terminal.json` independently of `owner.jsonl`. An uncertain delivery,
unverified withdrawal or failed durable closure requires review.
The previous worker lease must still be valid at renewal intake, even
when the new message itself is fresh. A reader can run ahead of its
sibling, but a raw or filtered stream that passes an unmatched opposite
stamp makes that scan impossible to complete. Reject it immediately.
The independent Uno watchdog remains 250 ms. A stopped
worker, an expired renewal or lost feedback withdraws traction. No callback
or local clock generates a controller report. No automatic mode switch
occurs. One request can fail after acceptance before any drive occurs.

### Resident camera evidence

The observer decodes and fits off the input executor. The owner reads
nonblocking datagrams. B engages and attempts zero from the input
callback independently of the observer, worker and console. A dead
observer, invalid decode, conflicting source clocks, invalid calibration
or ambiguous camera publishers invalidate optical evidence. None directly
withdraws traction. Camera info and images each need
advancing source stamps. Each keeps a separate wall timestamp for the
last advancing packet delivered within the 15 Hz correspondence window
(three frame periods). A delivery outside that window cannot update the
timestamp. The stream is marked unavailable after one visible stall interval
(0.5 s) without such progress, including while draining old packets.
The owner and worker check the same image progress timestamp. Polls
cannot advance it. Exposure age remains available for diagnostics.

Every valid rear fix and its conditional fit refer to the exposure.
A clear view or occupied image without a direct rear provides no fix.
Loss of support discards motion history and brake fits. During ordinary
cruise alone, a single registered, occupied image without a rear fix can
separate two direct fixes on opposite sides of the plane. All three
sequence numbers must be consecutive. The two direct exposures still
span at most 200 ms and the full bracket and interpolation allowance
determine the timing bounds. The journal records the intervening sequence
as `occupied_without_fix`. That image contributes no position, time
extension or progress. Clear, invalid, repeated or longer gaps discard
a partial crossing. Reacquire an anchor if a passage could be missing. During any outage the owner keeps enforcing electrical
source health, ownership, the controller and all deadlines. The worker
continues time-based holds and waits for supported measurements for
departure, crossing and parking decisions. A pending park request stays
pending. A stall, reversal, early return or unsafe braking margin on
valid observations still withdraws.

No outage pauses or extends a leg. In particular the cruise passage
budget at 118 is 26 s. A sustained outage can prevent progress and
cause this deadline to expire. The next progress deadline runs from the earliest
supported crossing time. Include both outer bracket uncertainties when
testing minimum separation. Reject a delayed bracket if another passage
could already have occurred. No missing lap can be inferred.

The passive drive monitor reports elapsed time, measured voltage,
programmed count, timing and lap-average speed from the latest owner
reply. A missing view and losses in optional journal or display output
appear separately. For fixed drives the existing half-second
polls show phase changes, departure proof or blocker, confirmed PWM,
measured volts, ramp progress and fresh optical chainage. The target
line distinguishes requested voltage from the expected voltage at the
selected count. If a matched position exceeds the 45 mm uncertainty
limit at rest, the monitor reports that condition even between color
exposures. During withdrawal and idle it shows the current firmware
count separately from the terminal zero verification. The last positive
timer count remains in the ticket. These displays grant no control
authority.

The owner checks for queued results again before sealing each resident
decision batch. It appends them in order to the measurements and journal.
Compare the check snapshot with the final intake, including the `late`
flag, exposure, processing completion, socket receipt and decision clocks.
The next detector packet carries the previous source and send completion
in `previous_sent`. This gives an upper bound on enqueue time. The next
resident event echoes the prior reply's encoding start, receive and
decode clocks in `delivery`. Missing follow-up records leave unknowns.

Admission and rest require direct evidence within the installed rest
interval. A verified resident zero hold can discard an unsupported
window within its original budget. Departure uses measured displacement
and recent advance. The whole visible secant must resolve forward motion
and exceed the position sensitivity of its speed over the delivery delay.
No extrapolated travel earns departure. The departure
budget continues to run through an outage.

Parking needs upstream entry and an uninterrupted approach. A missing
fix discards the approach. Wait for a new upstream entry within the
original park budget. With two or more fixes require resolved forward
speed. For each new measurement subtract travel over elapsed time and
late dispatch,
maximum coast and the joint endpoint and fitted-speed sensitivity from
the last rear coordinate. Withdraw if the remaining distance to the near
parking limit is negative. Only the last supported fix in an ordered
batch can trigger the normal cut. These empirical margins leave model
and registration errors unresolved. Verify actual rest separately.

### Emergency input contract

Kodi on MegaPegasus publishes the mapped controller on
`/oasis/megapegasus/input` and discovery on `/oasis/megapegasus/peripherals`.
For the DualSense report path the joystick add-on timestamps the earliest
support from the preceding empty HID queue. Kodi forwards the report stamp.
Kodi also has a frame fallback. Verify the actual producer and fresh reports
under unchanged controls when commissioning a new build. A ROS header by
itself cannot certify a physical switch or measure end-to-end B latency.

Station requires stable neutral for entry. It checks one captured Sony
054c:0ce6 DualSense, its scan and input profiles, mapped B and controls,
address, frame, matching Fast DDS participant, individual writer identities
and one publisher per stream. The per-connection Kodi motion publisher
identities are checked at discovery and admission without streaming motion
data. A new connection invalidates the association even at the same address.
This is a conservative connection check. The topic has no controller serial
number and cannot authenticate a physically indistinguishable substitution.

Every active input must advance in source time and remain strictly younger
than 200 ms in both source and Station receipt clocks. Check the prior expiry
before accepting another report. The dispatch deadline includes source age.
The existing 1 Hz scan and two-second discovery expiry remain separate.
Silence blocks further writes at expiry and the next scheduled owner check
withdraws. A duplicate, reversal in time, changed identity, ambiguous or
missing publisher or disconnected pad trips protection. B engagement takes
priority even on a stale frame. Intentional takeover releases autonomy and
requires fresh neutral before a subsequent manual command. No automatic
clear or restart occurs. The existing manual controls work outside a run.

While a resident lease is active, a trigger, vertical stick or isolated
button can invalidate neutral without cancelling that lease. The pinned
stop channel must stay healthy throughout. A or X together with an absolute
right-minus-left trigger difference of at least 0.001 is a manual drive
request. It withdraws autonomy at zero. The operator must return to fresh
neutral and make a new input to drive. B takes precedence even in the same
report. Foreground leases retain their neutral requirement.

Read `controller_events` on owner journal receipts. The bounded list records
neutral transitions, takeover, B and channel faults with session, source
and receipt clocks, writer and connection identity and event-specific
values. A burst beyond 16 entries retains the latest event with a dropped
count. Unexpected resident lease loss is protective. Use the recorded
events to distinguish manual takeover from a stop command or channel loss.

| Former foreground responsibility | Resident enforcement |
| --- | --- |
| Live launch and stale request rejection | One-time challenge, generation, fresh local dispatch, single-use request and session |
| Client progress | Serialized local requests, per-write deadlines, lease, worker liveness and independent firmware watchdog |
| Input availability | Live, advancing DualSense reports and discovery, separate from command progress |
| Loss of terminal or console CPU time | Ends monitoring after acceptance. The operator retains B and independent source control. |
| Stop and terminal evidence | Same owner withdrawal and journal, durable result, verified zero and rest, fail-closed pending reservation |

### Deployment and rollback

Stage and test privately first. The new control drop-in supplies
`OASIS_TRAIN_ROUTES` to the conductor. Verify the effective child and
`resident_available`. The worker must inherit the management user's home.
Install the matching agents
`scripts/train/aux.py` on Station as `~/.local/bin/oasis-train-aux`.
Compare hashes. Under the control overlay run
`python3 -sBP ~/.local/bin/oasis-train-aux status --station` and verify
the ROS service `/oasis/homeassistant/set_plug` is discoverable.
The Station helper reads the four retained patio plug values from
`homeassistant.local` with Python Paho and uses the existing ROS SetPlug
service. It needs no SSH connection. Test a complete on/off interval
separately under authorization. No RGB command is involved. The helper
holds the exclusive Station lock until release, EOF or timeout. A
resident lap holds for up to 600 s. A drive reserves its session plus
180 s, up to 3,600 s. A missing helper, overlapping hold, unconfirmed
switch or early helper exit prevents successful operation.

If Aux is already on at setup, ordinary drive uses the existing light.
The helper acquires its lock and makes no switch in either direction.
Check for separate holds on Home Assistant as part of fleet admission.
Keep the same camera checks for departure, motion and parking. Expect
`already_on` at closure. Other lap operations still require a new owned
interval. A light switched on by the helper is restored only if the
same interval remains current. Preserve manual changes.

The Station helper keeps its ROS client alive during a hold. For off it
allows up to three six-second discovery waits before the sole dispatch.
It rechecks the retained state and ownership timestamp after discovery.
A missing service reply still requires observing the retained transition.
The worker allows up to 120 seconds for final cleanup after withdrawal.

Read the terminal `operation_outcome` and `withdrawn` separately from
`aux.result`. The latter records `not_started`, `already_on`,
`restored_off`, `state_changed`, `timeout` or `unverified`. A verified
restoration sets `aux_off`. A changed interval is preserved. An interrupted
worker cannot certify restoration. Inspect the retained state and helper
detail before recovery. A cleanup error can fail the overall request even
when the operation completed. Never replay a route to recover the light.

Test the actual B path with traction isolated before commissioning. Verify
all route, equipment and calibration hashes and both clients. Keep the
previous prefix and links. Use the control-only replacement below during
verified idle. Inspect `train.sh status`, the stop file and the unchanged
reservation after activation. On rollback restore both matching links and
the prior control drop-in and recheck the same facts. Never replace a
service to clear an interlock. A crash cannot resume a route. On restart
the worker records an unfinished request as interrupted. A pending booking
remains for review and interrupted execution is interlocked. Retain
`request-ID.json`, `resident-last.json`, the session directory and pending
file. An interrupted owner can leave a partial journal. Do not infer zero
or rest from a service restart, a controller release or an absent console.

## Installation and recovery

Use `oasis_tooling/scripts/station/stage.sh` with a new private prefix,
verified camera calibration and compatible PyAV. Stage reviewed index
`routes/routes.json` and its digest-named JSON files read-only with the
release and include them in SHA256SUMS. Verify source, package resolution,
actual OpenCV array operations, calibration, recorder libraries, unit
overrides, effective discovery and the retained Uno before activation.
Keep the currently working control release as verified fallback.

Under Station maintenance procedures, install the same digest files at
`$OASIS_STATION_DIR/plans/<sha256>.json`, private directory, mode 0400,
no symlinks or overwrites. Verify identical existing files. Use the
management wrapper and [sealed control transaction](motor-pwm.md#station-software-replacement) for a
separately authorized activation. Preserve the live directory, stop file,
accounting and split services. Verify the running child, sole endpoint,
neutral, B state and continuously fresh electrical and camera observations.
Only then link the Station command to `RELEASE/train` and check status
and passive prepare again. Revalidate all after a release or equipment
change. On failure use the matching prior control release and restore
its CLI mapping or leave the new command unavailable. An older owner
without operation version 1 cannot accept this interface.

Before traction the Station client reserves the full plan plus
one second in `operation.pending` before acquisition. A successful run
moves it to `<session>/reservation.json`
beside the ordered numerical `owner.jsonl` and `park.json`. Research also
keeps client events, recorder counts and the microphone index. Its
reservation locates bulk files in private volatile storage. Inspect and
verify these promptly. Preserve
numerical evidence and review retention before reclaiming RAM. Keep older
records available for offline studies. They do not affect later drives.

When an accepted resident drive ends in a verified protective stop,
Station archives the full booking as `reservation.interrupted.json`
during closure, before publishing the terminal ticket. It checks the
claim, route and session against the reservation, the independent
terminal firmware zero, the failure and cleanup records, Aux
and fresh idle ownership. The failed ticket reports `booking=archived`.
This neither clears a latch nor retries the drive. A new command still
requires full live admission.

Unverified stops report `booking=unresolved` with a separate
`booking_error`. A pending file blocks another start. Review any
remaining booking, recorder, owner, equipment and withdrawal before
maintenance archives it. Pre-launch failures, crashes, manual takeover,
lap and research interruptions are outside automatic reconciliation.
An incomplete capture stays incomplete.

Stage a matching standalone console on the Mac with
`oasis_tooling/scripts/station/install-client.sh NEW_ABSOLUTE_DIRECTORY`.
Verify the two-file manifest there and compare the console to the source
of the release. Keep the old link target. Atomically switch the local
`~/.local/bin/train` symlink to the new directory's `train` file and
check both passive commands. The launcher marks the local shell and
Station. Preserve the two marker installations on rollback.

## Which mode to use

For an ordinary lap use the installed command directly once
the installation and local checks are current. No checkout,
dataset, new route, rebuild, pre-warming command or extra recording is
needed. A stale command link after another rollout can point at a different
owner. Check the effective service overlay and the installed release
when recovering. Preview checks version, exact digest, local calibration,
direct source health and origin. It cannot replace human inspection.

**Ordinary.** The existing control service owns a local decision process.
No microphone, archive reader or new ROS subscription starts. The owner
requires the matching reservation and a live emergency input. Each
dispatch is also limited by command age, the previous write, the decision
clock, electrical freshness and
the active exposure. The 250 ms independent Uno watchdog is unchanged.
The owner checks the six original electrical readers and recent local
state, uncertainty and joint publication against the recorder's 215 ms
progress interval. Camera source and calibration checks use the
[resident camera contract](#resident-camera-evidence).
Direct camera and electrical source clocks remain independent. The local
publication check cannot attest to delivery at another subscriber.

**Research and moving observation.** The Mac sender uses a monotonic
50 ms schedule. Output can wake the sender early without producing extra pulses. It skips missed periods
and stamps each write with the actual wall clock. A blocked foreground
sender cannot generate attendance elsewhere.

While one foreground request is outstanding, the same decision thread
waits for both the reply and the foreground pipe. Only a validated line
advances the monotonic receipt. A read never schedules a new decision.
The previous receipt expires before draining any backlog. Sender stamps
must increase and remain within the existing clock and age bounds. The
owner still sees the latest receipt carried by each serialized request.
Journal intervals can therefore span multiple received pulses. A gap
alone cannot identify a delayed sender, SSH delivery or receiver.

When the SSH process exits unsuccessfully, the Mac console prints the
last 32 completed writes as `attendance_writes`. Each entry holds the
sent Unix ns and the Mac monotonic seconds before and after writing.
The Station failure record includes `attendance_receipts` with the same
sent Unix ns, Station monotonic receipt seconds and Station Unix ns
at validation. Compare stamps for alignment. Subtract monotonic times
only on the same host. A cross-host wall difference includes clock offset.
A killed client may leave no diagnostic tail.

If an outstanding renewal and its failed stop arrive in the same owner
tick, the matching failure takes priority. This preserves the protective
stop even when the original reply socket has closed.

New raw pairs and direct observations survive ticks without a decision
request. A full queue or expired evidence fails closed. The journal
retains ordered numerical batches, support and covariance, meter metadata,
local views, supervisor, faults, decisions, timing and withdrawal. Check
its sequence through the idle result. The worker has 256 slots. A write
error, saturated queue or 250 ms without progress while behind fails the
operation. Closing uses bounded sentinel insertion and join. Durability
is checked after withdrawal. An interrupted decision process may leave only the
pending booking and the owner record. Review `failure.json`,
`closure.json` and any exception notes separately from the actual stop
and subsequent fresh zero. A closure error never authorizes a retry.

**Research.** Only explicit research adds all eleven native subscriptions,
the microphone and their independent progress checks. Require the
original archive checks, even if the mechanism parks successfully. Retain
failed discovery evidence, even with no native packet. For passive
commissioning use the [electrical interface](station-electrical.md).
The train observation command involves physical travel.

**Passive diagnostics.** An idle local Linux autobound status peer can
request `sample_batches` for up to 600 ticks. One nonblocking copy carries
the original clocks, callback batch and queue metadata. A send error
ends that copy. A command, owner, stop or demand ends it too. There is no
diagnostic command authority. Verify every counter and never substitute
archived file visibility for owner receipt time.

## Control and evidence inventory

The conductor is the sole writer. The Station client checks the immutable
route, verifies the equipment and calibration and sends ordered decisions
through the existing socket. Only a current renewal can command a write.
The owner repeats validation before acquisition and requires a subsequent
measured zero. Loss of identity or state, an intervening stop, a changed
generation or a changed file invalidates readiness. Passive inspection
cannot renew a lease. Ambiguous competing commands cancel.

| Class and owner | Values, provenance and purpose |
| --- | --- |
| Physical equipment, Station installation | One common bridge and two injection points. Uno R3 D4 direction, D5 PWM, A4 green minus A3 blue, A0 supply, FF1/FF2. Pololu input plausibility 5.5–30 V plus tap headroom. See [installation](station-traction.md). Neither the adapter nor these bounds rate the motor. |
| Installation configuration, Station maintainer | Uno 758303334383514071D1, mux 1 and 6, ACS37800 address 0x60, native 48 kHz mono S16_LE. Private owner directory and Unix datagram socket, one writer, one current neutral pad and one publisher per input stream. Deployment scripts own overlay and unit policy. The plan pins equipment bytes and four calibration files. |
| Measured calibration, measurement modules | Indicated target scale 0.020527 duty/V from 7 V calibration, nearest supported center of a 1023-scale command bin. A3 divider 17.80/9.84 and A4 17.78/9.89 kΩ. Rise/fall poles 5.77/5.64 and 6.28/6.15 ms characterize taps. They cannot predict stall. See [electrical](station-electrical.md). |
| Hardware and protocol, bridge and Evidence | Timer0 8-bit compare, digital endpoints 0/255. Forward plans allow 1–254 inside zero endpoints with 3–60 visits. Exact ADC and timer join, 22 words, 10 retained samples per tap, A0 factor 2, 1023 clipping and 80 ms settings support. Bandgap plausibility 1023/5.5 to 1023×1.2/4.5 codes. Aperture check includes half separation and 588 µs. Both indicated taps within 50 mV for zero. |
| Hardware and protocol, local authority | 100 ms owner iteration and dispatch, with 200 ms for unchanged resident drive renewals before parking. Resident stop channel age below 200 ms. The 250 ms lease and independent MCU watchdog remain separate from camera progress, manual input, sensing and writer checks. Separate clock shift limit 50 ms. Nominal 25/30 Hz electrical sources with maximum adjacent gaps 65/55 ms. These are individual gates, never a bound on stopping distance. |
| Statistical uncertainty, source and relays | [Measurement contract](station-measurements.md) defines units, paired scatter, clocks, quality, source support and covariance. Electrical history uses 25 scans and 30 reports, panel fits use five exposures. Unknown covariance remains unresolved. Retain joint pairs and source times through the journal. No ratio, population center or confidence score vetoes dispatch. |
| Empirical observation, crossing module | 2 mm registration allowance and 80 mm/s² interpolation curvature over at most 1 s. Enlarge the outer crossing brackets at both ends. Exposure reuse and registration bias remain shared. These allowances are conditional, separate from sample SD. |
| Operational policy, ordinary modes | Motor targets 7.30 V nominal, 8.45 V maximum with X. Normalized triggers and Child sticks ±1, command zero tolerance 0.001. Stable neutral ≥250 ms in both clocks. Kodi scan 1 Hz with a 2 s lifetime. Person Cruise threshold right third, loss delay 0.1 s and unique Kinect frames with DDS freshness. Start reverse profile uses 3.905 and 3.976 V for 0.2 s each, 0.2 s hold then 2.5 s to 6.59 V. See [PWM contract](motor-pwm.md) and `input/park_mode.py`. |
| Operational policy, foreground console only | SSH connect 5 s, READY 6 s, initial pulse 1 s, 50 ms console cadence, accepted pulse age strictly −50 to +200 ms and gap below 200 ms. Bound reads to eight 1024-byte chunks and 2048 buffered bytes. Abort entry after 3 s or 15 s with 10 s research pre-roll. Two seconds for console exit and separate final rest check. No reconnect. |
| Operational policy, service | One-second local socket timeouts. Up to 16 command packets per update and 16 camera packets per drain (initial and resident reply), 4096/16384 bytes, 65536-byte reply. Eight recent pairing keys and 256 queued owner records. Camera restart delay 10 s while unleased. Check withdrawal after 50 ms and retain a 1 s tail. Feedback overflow terminates. Drive journal loss is diagnostic. |
| Operational policy, research recording | Floor 2 GiB each on disk, RAM filesystem and available memory. Discovery ≤30 s and heartbeat age <180 ms to enter. Research event plan ≤420 s, client reserves final second, terminal wait +10 s, audio/native budgets +40/+45 s. Native queue 32 MiB or 512 packets, audio 512 blocks. Failed client checks after 1.2 s, audio join 6 s, native wait 8 s then termination wait 5 s. Finite step studies retain their separate 90 s limit. |
| Experiment-specific policy, installation reviewer | Exact finite itineraries, operating points, passage budgets, electrical screens, approach and rest support come from the digest. See the reviewed plan and its METHODS.md. No optical study selection, ladder scoring, contact diagnosis or historical voltage prediction is required by Station. |

During a trace, compare successive `timing` samples on the owner thread.
They carry monotonic ns, thread CPU ns and, where supported, cumulative
voluntary and involuntary switches, input and output blocks and major
faults. Compare tick and withdrawal intervals with the zero attempt,
marker touch and directory sync. A long wall interval with little CPU is
compatible with either blocking or descheduling. Inspect block counts and
switches alongside independent sensor, recorder and DDS times. Counters
alone cannot identify a syscall or attribute kernel writeback.

### Final verification

After a failed exchange, check the original session, ordered withdrawal
and zero timestamps, fresh electrical evidence and released ownership.
A latched E-stop with an explicitly protected result can satisfy these
checks. The failure record then sets `verified_protective_withdrawal`.
It remains a failed operation. Preserve the latch and booking. Idle
admission and successful parking still require a clear latch.

A terminal operation requires an idle reply for the original session with a
completed result and a positive zero timestamp after withdrawal. Inspect both
firmware-backed tap means (A3, A4 in V) from the exact timer batch. A small
difference alone cannot establish zero. The final two-second check uses the
same bounded direct-rear window as the origin. Repeated identical exposures
provide no new support. A long gap starts a new window, while a missing,
stale, contradictory or reordered reading fails verification. The deadline
includes receipt of the qualifying status. Keep the pending reservation
through failed closure or verification and review any interrupted transfer.

The latest camera timing record retains source, publication, DDS receipt
(or callback entry when unavailable), callback entry, processing completion
and owner receipt in wall ns. Match the source to the direct view. Compare
these intervals separately from the monotonic recorder heartbeat.

The close observer can supersede waiting intra frames before decoding.
The reader keeps its own complete archive queue. Compare publication
sequences, exposure times and callback indices with the native camera
tape. A sequence gap alone cannot identify which queue lost a packet.
A skipped frame supplies no evidence. Preserve every detected loss and
stale observation through the ordered decision batch. A failed transfer
of a completed detection invalidates the observer, including during
parking. Bound correspondence by elapsed exposure time. The local
recorder discovers all eleven Station sources. After discovery, absence
or ambiguity of either camera source marks the archive incomplete at
closure. The heartbeat continues to require all nine other sources.
