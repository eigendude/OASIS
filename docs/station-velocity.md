# Attended velocity regulation

The operator console requests one immutable operation. The managed worker
on Station estimates and proposes a forward PWM. The existing owner still
decides whether a dispatch is eligible. The remote console never schedules
PWM. Its attendance, the independent DualSense channel and B are required.

## Commands

```sh
train.sh configuration
train.sh status
train.sh preview-drive --speed 0.5
train.sh preview-drive --speed 0.45 --seconds 15 --commissioning
train.sh preview-drive --speed 0.5 --laps 10
train.sh drive --speed 0.5 --attended
train.sh stop
train.sh last
train.sh doctor
```

The speed unit is m/s. Supply one of speed, voltage or raw PWM. Duration
and lap goals are mutually exclusive. With neither goal, regulation
continues until operator action, expiry of the existing session allowance
or withdrawal. At 0.500 m/s the 9.909238596594932 m circuit takes 19.82 s
at target. A speed goal ends in a coast. The nominal count is an empirical
preview, never an open-loop fallback. Voltage operation and td5 keep
their original plan keys, digests and parking behavior.

The commissioned list is empty in this release. The discrete 0.450 and
0.500 m/s points are candidates for supervised commissioning only. A
preview can describe a candidate even if machine admission is blocked.
Previews never reserve the train. An unavailable assembly or speed,
unresolved previous booking, duty policy without a variable-count rating,
calibration mismatch or stop interlock prevents operation. Unknown
endurance remains unknown. A learned parameter never changes an equipment
limit or the stop channel.

### Selection and acceptance

`configuration` compares the installed command binding with the running
owner's binding. A drive automatically selects the reviewed yellow Motor
01 assembly. Append `--configuration` followed by its entire assembly
SHA-256 to require that exact selection for one preview or drive.
A prefix, name, changed component revision or request on a voltage drive
cannot select a speed configuration. This is a software declaration.
There is no motor identity sensor. A hardware substitution requires
physical reidentification and fresh commissioning before use.

The installed yellow-m01.json is a self-contained registry snapshot.
The [component contract](train-components.md) defines the replacement
procedure. Regenerate that document with the producer, verify all
dependencies and data provenance and bind a new review to the complete
assembly, model, timing dataset and controller. Review equipment, camera
and survey pins, operating domain, covariance and load limits again. Reset
and independently establish the approved speeds. Verify measured commands,
withdrawal and independent motion on the new configuration before recording
approval. The registry's content hash alone cannot approve a drive.
Replacing this control package does not require flashing firmware or
replacing sensors, cameras, the bridge or the tracker.

Use `train.sh preview-drive --speed 0.5 --commissioning` to inspect the
trial separately. The supervised pilot uses its own operation key with
a `-trial` suffix and a distinct digest. Only the matched recorder path
selects this key on the Mac. The request binds the exact target, goal,
assembly and pilot mode to one resident ticket. All normal freshness,
generation, reservation, progress and withdrawal checks still apply.
The pilot session is capped at 340 s so the 445 s recording also covers
setup and withdrawal. There is no persistent pilot selection or change
to equipment settings.

The commissioning harness sets OASIS_TRAIN_SPEED_RECORDER to the matched
local recorder socket for the ordinary attended command. The console
challenges live primary and secondary optical recordings before sending
the request and confirms the binding during monitoring. It retains the
fleet claim for evidence closure. Preserve the ticket, independent
observations and exact controller inputs through electrical withdrawal
and the post-cut tail. Do not repeat an interrupted operation. Review
the initiating evidence before any new request.

## Which evidence each operation uses

| Operation | Required evidence | Termination |
| --- | --- | --- |
| Speed regulation | Installed electrical and optical checks, two-view T0 origin for a recorded trial, local acquisition for ordinary drive, continuous Station pipeline and stall checks, matched fused velocity, supported progress passages | Timed goal, requested lap count, normal stop, expiry or withdrawal |
| Program | Immutable profile, scheduled visits and dwell, T0 origin and measured progress for entry profiles, applicable event crossings and measurement gates | Specified coast or separately qualified return |
| Normal coast | No parking fit. Electrical zero must be verified after withdrawal. Independent optical samples support any physical rest claim | Power removed at the goal or explicit stop, wherever the train is |
| Precision parking | Explicit park or a return profile, Station crossing geometry, measurement timing, arrival visibility, calibrated conservative braking fit and final rest | Retain rejected as well as accepted fits |
| Protection | Independent physical stop, supervision, electrical screens, watchdogs, progress and machine interlocks | Never wait for a crossing, camera or fit to remove power |

A first supervised preview can activate an idle evidence subscription.
Allow time for discovery and an uninterrupted 1.5 s history. A subsequent
read-only preview must show readiness. An absent or changing publisher,
conflicting position, stale exposure or excessive uncertainty blocks
launch. A preview neither reserves the operator channel nor substitutes
for the resident's fresh checks.

Recorded speed trials and T0 entry programs require a stationary rear
contact in two independent registered color views. Each view needs at
least six exposures spanning 850 ms with gaps up to 200 ms, at most 25 mm
spread and less than 12 mm/s fitted drift. The 45 mm agreement screen
and the fused position variance veto are independent. Neither is a
deterministic position guarantee. Keep the full shared uncertainty.
Direct travel requires multiple new exposures after confirmed traction,
consistent forward displacement beyond local uncertainty and a live
tracker. The 4 s origin limit and subsequent departure watchdog prevent
waiting a circuit to diagnose a failed start.

The Station observer must remain live. A clear field at rest is eligible
only with consistent observation history. The ordinary acquisition path
still has a bounded clear-view approach. Recorded speed trials also
check supported forward progress within 750 ms. A first partial circuit
may establish a crossing anchor after a verified T0 wrap. Only subsequent
supported complete circuits count. Retain the passage deadline and
independent duty limits. Elapsed cruise duration starts after measured
departure and can expire between crossings. A goal or normal stop can
coast anywhere. Parking requires a separate explicit request. Calibration
files used for Station health and crossings remain mandatory.

The initial command at departure is 63 counts. Regulated entry uses 68
and a reference ramp from 0.33 m/s at 0.15 m/s². The worker calculates at
most one proposal per fresh original exposure, no faster than once every
300 ms. It may change by at most seven counts in [63,102], at least
300 ms after confirmation. A change is subject to the short dispatch
window. A renewal with no count change retains the existing separate
deadline. Every changed count starts a new electrical evidence interval,
including changes within one cruise leg. Session and continuous-duty
expiry are independent of setpoint error. The 250 ms authority lease
is never extended to cover computation or a missed meter update.
A historical 55 ms meter gap is a delivery observation. It does not
identify an actuator delay or replace a protection threshold.

## Evidence and replay

The only new ROS inputs are the existing fused track posterior and
optical status. Join their identical query stamps and contributor masks.
Preserve publication and receipt times, callback times, source sequences,
unwrapped rear chainage, original observation time and the 2×2
conditional covariance. Repeated exposure stamps do not earn a new
integral update. At admission or powered departure require current
support. During regulation hold for an unsupported update, withdraw on
a persistent gap, a malformed estimate or incompatible history. A held
count still needs every electrical check and worker renewal.

A usable query is at most 100 ms old. Original support must be within
250 ms and the conditional velocity standard deviation at most 0.12 m/s.
At 750 ms without usable original support the worker requests withdrawal.
A stale optical measurement never renews the independent watchdogs.
The tracker already propagated the state from exposure to query.
Only propagate from query through the confirmed interval and a single
53 ms future dispatch estimate. Keep the full original age at application.
The newest eligible posterior must follow the latest confirmed change.
No extrapolation across a pending PWM transition is allowed.

Use the signed rail plateau after settling at the confirmed count.
Rebuild the recent same-count history from the journal. The step to an
expected application holds that input and retains the duration from
the last measured scan. A discrepancy outside the reviewed range is a
fault. A bounded correction to the loaded PWM scale compensates modest
supply variation. The conditional linearized parameter term is separate
from tracker covariance and the assumed common acceleration scale.
Unmeasured registration bias, cross-covariance, pickup and temperature
cannot be removed by repeating an observation.

The yellow bridge profile uses four equal nominal loads for grade and
turn. Preserve the two-contact profile in its historical partition.
The 160 mm chord determines tracking pitch.
The effective powered damping cannot predict passive motion.
The force controller uses the upcoming load and a bounded PI trim.
Saturation freezes outward integration and the external slew limit
freezes trim. A change in the loaded controller, gains, timing scheme or
assembly requires a fresh acquisition. No optimizer runs during a drive.

Replay the owner journal in sequence. Reconstruct Operation from its
embedded request, prepare the exact track archive and use the previous
owner reply and recorded wall and monotonic decision stamps. Compare
the selected count, pre- and post-update controller state, propagated
state, uncertainty and diagnostics. Keep holes and withdrawals. The
owner journal is optional for actuation. A missing or dropped record
limits reproducibility and must be reported. Never use the later
optical trajectory as a causal input.

For each actual transition bound application between the later of
issue and the previous old scan, and the first compatible new timer
scan, subject to the MCU clock mapping. A successful write is neither a
firmware timestamp nor a voltage observation. Inspect signed tap response,
both filtered feeder branches and later direct motion separately. Avoid
adding a second delay or electrical filter to confirmed history. New
optical motion after electrical zero is compatible with coasting. Report
final position and uncertainty only where independent evidence supports
them.

## Recorded departures away from Station

A speed commissioning request uses the global T0 rest and direct motion
proof from the [program interface](station-operation.md). Its passive
preview starts the exact color evidence reader. Allow four seconds for
history, then inspect the result. A cold preview is never a launch.
At verified zero the worker obtains a new rest window from two agreeing
cameras and checks the fused estimate. An occupied Station also requires
a continuous local rest window. After power, three fresh same-camera
observations must establish forward motion inside the original one-second
departure budget. A crossing, prediction or source change cannot do this.

After this proof the speed controller takes over at 68. New supported
exposures must advance the high-water mark by more than 45 mm with
forward speed above 0.06 m/s within 750 ms. Holds and reused stamps do
not renew it. The original loss, electrical, local stall, passage and
owner deadlines still apply. A duration begins at the motion proof.
The ordinary voltage route retains its own acquisition procedure.

A T0 excitation program keeps direct travel checks throughout its
positioning and excitation phases. A speed trial has no randomized
excitation. Archive each as its own operation with the effective Desk
epoch, complete resolved configuration and original optical evidence.

A global departure can reach the timing plane after only part of a lap.
The first valid Station bracket after a supported forward wrap through
J0–J3 may establish an anchor. It earns no lap. Keep both bracket
endpoints and the normal minimum time for every subsequent lap.
Loss of correspondence never restores the initial exception.

## Terminal breakaway

A recorded T0 program can measure a single departure at PWM 63. This
mode requires a standing entry, one 400 ms hold and a terminal coast.
The minimum starts at the first firmware confirmation. Station also
checks 400 ms on the worker monotonic clock from its first observation
of that confirmation. The original departure deadline continues to
run. Station must observe direct forward movement after confirmation
and retain support until the cut. A missing or changed confirmation,
lost support, failed departure or protective stop cannot complete the
program. Protective withdrawal always has priority over minimum dwell.

An illustrative preview profile for a measured 956 mm origin is

```json
{
  "seed": 208,
  "end": "coast",
  "breakaway": true,
  "entry": {
    "origin_mm": 956, "travel_mm": 0, "half_mm": 0,
    "speed_mm_s": 0, "tolerance_mm_s": 0, "cut": 0
  },
  "steps": [{"op": "hold", "pwm": 63, "ms": 400}]
}
```

Use `train.sh preview-program FILE`. The `k` immediately after the T0
entry binds this mode to both the key and the resident digest. Ordinary
programs omit the field. Their first timed visit still starts only after
the departure proof, including when the visit shares PWM 63 with departure.
Retain the first confirmation, worker observation, first measured movement,
cut request, firmware zero and independent rest as separate events.
A 400 ms minimum alone predicts neither powered duration nor terminal
chainage. A preview cannot establish a safe route or resolve a previous
refusal. Each operation needs its own origin and terminal coverage screen.
