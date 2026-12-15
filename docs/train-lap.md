# Standing lap and right-side approach

A lap starts from rest over the Station board, travels left, leaves the
camera and returns from the right. The distinct arrival landmark is the
leading yellow end rail on the platform. Keep [local repositioning](train-campaign.md)
separate. Its uphill return uses negative traction. Both a lap and its
optional final approach use positive traction only.

## Continuous qualification

Keep standing starts, rolling intervals and five docked cycles as separate
experiments. Use `flying` on both clients in place of `lap` and start covered.
The camera command below uses `--lap --flying --jpeg --retain-all
--until-stop` in place of `--lap --seconds 300`. Keep the native images and
distributed detection rows. Write the clip's `stop` file after the post-roll.
Check free space on all recording hosts before launch. Never attach a job
timeout to either client. A recording failure must still stop the run.

Preflight the exact Station, driver, supervisor and camera versions, epoch,
unique writers, clock, idle output, neutral controller, latch, scene, fresh
streams, physical containment and route. Verify the plan and permission
before issuing a grant. On Station use `Grant(..., flying=True)` with
`issue_lap(..., experiment="flying")`. The private plan binds the camera
and both roles to six returns. The 15 s admission window prevents replay.
After acquisition verify the original grant and purpose throughout the run.
Never renew by creating another identity mid-run.

After a witnessed launch use the same +2.55 V cruise through the first
five moving arrivals. Require the leading platform rail after right-side
reentry, a fresh hidden transition, uninterrupted leftward optical flow
through the handoff, and a calibrated moving rear edge. Count the first
hidden publication only after corroboration. Require a new clear edge and
witnessed exit for the next circuit. Keep current protection active across
boundaries. The 85 s missing-return guard and shorter phase and
no-progress checks apply to each circuit. Both clients must verify the
final covered stop and rest. Treat a partial sequence as a failure, keeping
its measured edges. The optional `flyby` plan stops at one moving return.

On interruption preserve the raw reason, role logs, video and manifest.
A lost process can leave a provisional technical failure in an unlocked
recording. Review both logs for the initiating event and append any
reclassification without overwriting the original. Label operator stops,
safety trips, technical failures and administrative interruptions separately.
Log preflight interruptions even when no recorder or grant was started.

## Set up the observers

Use the [persistent Station](train-restart.md) with a private grant
directory, the existing Telemetrix bridge and one conductor. Run matching
client and camera revisions. No firmware operation is part of this workflow.
Keep both paths and the full loop clear and contained, including the blind
turn. The Hallway view can corroborate the route, but cannot see every rail.
Keep the PS5 neutral with B and power isolation available. Never clear an
E-stop in a campaign.

On the vision host use the [registered camera workflow](train-camera.md).
Obtain an empty reference, an empty board at the current camera pose,
and a seed for the trailing panel in the registered image. Verify the
perspective, scene and the actual tracked landmark before admission.
Use a new output path.

```bash
python3 -m oasis_perception.nodes.boxcar_video "$CLIP" \
    --reference "$REFERENCE" --current-board "$CURRENT" --seed "$SEED" \
    --lap --seconds 300
```

The optional `--jpeg` switch selects the Station
`image_raw/compressed` topic instead of transporting the full BGR
array. It uses the same camera info, frame, stamp, checkerboard and
registration. The recorder checks the JPEG envelope, BGR transport
format and decoded geometry, stores the received bytes and tracks the
decoded frame. A bad image fails the recorder. No transport fallback
or automatic grant is performed. Retain raw mode as the default.

Before using a changed feed, verify matched detector stamps and the
moving edges in the intended lighting. Measure exposure to callback
and the age of the previous exposure at each new receipt. At 15 Hz
a 200 ms callback latency can exceed the 250 ms deadline on the prior
image. A short successful idle check does not guarantee delivery under
active recording. A lost deadline must still stop both roles.

Every exposure carries a stamp, fingerprint and separate front and rear
coordinates. The lap clients require rail version 1. Absent edges are
expected while away. The stream itself must remain live. For review match
the distributed checkerboard detections to images by exact exposure stamp.
Keep Hallway timestamps separate. The platform is wider than the yellow
side. Its projection onto the 201 mm side plane is approximate. Never
subtract the front from the rear to measure displacement.

## One experiment per grant

At Station confirm fresh idle status, free mode, no owner or pending neutral
interlock, zero output, healthy feedback and a stable idle epoch. In free
mode the conductor yields manual ownership after two continuous seconds
of fresh neutral reports, zero command and duty, and fresh feedback within
±0.10 V. Input or a feedback excursion restarts the dwell. The last
neutral report retains only its original lifetime for immediate manual
reacquisition. Keep Bluetooth connected. Wait for the published owner to
become `none` before issuing a grant. The separate placement dwell, manual
takeover, B and all 250 ms deadlines still apply.

Start independent standby processes on Station with the current idle
epoch and the same unused approval path. The commands below assume the
workflow launcher uses the matching checkout. Each role also works via
`python3 -m oasis_control.cli.train_cli` in the matching ROS environment.
They cannot move the train without admission.

```bash
train supervise lap --motor 01 --mode live --approval "$INBOX/$EPOCH.active"
```

```bash
train test lap --mode live --approval "$INBOX/$EPOCH.active" \
    --motor 01 --wagon 'rebuilt reference boxcar' --data-dir "$RUN/data"
```

The default entry is `covered`. Only for a verified interrupted approach
from the right, add `--campaign-start clear` to **both** commands and use
a fresh grant with that entry. This selects a five-second local approach.
It can earn `docked` only. A visible board alone is insufficient to select
this mode. Do not use it to search for a missing train or retry a fault.
Do not pass `--auto-trials` to either lap role.

Use the PS5 over Bluetooth for B from the desk. Switching transports at
rest is routine. Leave Station, the input service and Telemetrix running.
Confirm the actual transport, the sole fresh controller, neutral and B
availability. Check for an active Bluetooth discovery scan and inspect
report continuity at Station. A connected icon alone is insufficient.
If the controller disappears or its reports expire, Station stops locally.
Log the interrupted attempt. Never synthesize reports, reuse a lease or
transfer authority to a different live device. A replacement controller
can provide a new neutral report after disconnect. Require fresh evidence
before any new grant. E-stop always remains latched across the switch.

The trusted campaign process checks both standby identities against the
only two command writers, the unique camera writer and single conductor.
Verify a fresh five-second window of neutral reports, zero request and duty,
feedback within 0.10 V, no E-stop or faults, valid paired meters, continuous
images and the expected board state. During Phase 2E the preflight also
required no more than three pixels of spread and at least 150 seconds
remaining on the recorder. Check the available budget before every grant.

Use Station's monotonic clock and current writer IDs. The admission step
below is the live authorization boundary after all of those checks.

```python
import time
from oasis_control.train.grant import ADMISSION_NS, Grant, issue_lap

now = time.monotonic_ns()
grant = Grant(epoch, now + ADMISSION_NS, "live", driver_gid, supervisor_gid,
              camera_gid, entry)
issue_lap(inbox, grant, now)
```

Here `inbox` is the absolute private directory as a `Path`. The existing
conductor consumes its usual single-use campaign envelope. A second
purpose record binds the exact line to the lap or approach plan, voltage
and deadline. The two clients check it on admission and throughout the
run. This is a client restriction within the conductor's existing 3 V
envelope. The conductor does not independently validate route geometry.
The 15-second admission window never extends a lease. Preapproval omits
the A step for this session only. Retain the neutral dwell, B toggle,
manual cancellation, both 250 ms leases and the independent watchdogs.

## What counts

1. Verify stable placement and camera rest for two seconds with at least
   24 frames and at most three pixels of spread. A covered start requires
   a calibrated rear edge and a departure plan from the current pose.
   For approach only, verify the distinct front rail at x 400–565 and
   projected X +35 to +110 mm with a clear board. On the registered
   view x 411 maps to +42 mm. Stop at first occlusion. With a visible
   board abort at x 300 or the projected distance to X −6.1 mm,
   whichever comes first. At x 411 this leaves about 48 mm before
   cancellation. The absolute guard remains 115 mm including coasting
   observations. A clipped right border can mimic a trailing edge.
   Confirm the actual landmark and registration before each grant.
2. Request +2.20 V at 1 V/s. Require 3 mm of progress and 1.5 V feedback
   by 3.75 seconds. A lap needs at least 5 mm before first visibility,
   two distinct consecutive visible observations and a witnessed exit
   at the left crop by eight seconds. Rolling exits also require two
   visible observations. A hidden sample resets a pending reveal. Use
   the observed travel limit computed below. Switch to +2.55 V
   after confirmed departure. Do not adjust it in the blind section.
3. Pair Station and far RMS current by exact stamp. A gap over 160 ms,
   unmatched scans after initialization, a Station reading at or above
   450 mA, or a far reading at or above 300 mA cancels. Once loaded,
   four consecutive pairs at or below 140 and 60 mA respectively signal
   possible contact loss. Ignore idle pairs in the position proxy.
4. Use a seven-pair median of Station divided by the sum of readings.
   This dimensionless share is only supplementary. Require an ordered
   excursion through ≥0.55, ≤0.54, ≤0.42 and ≥0.50 with stages 2, 3 and
   4 reached by 25, 48 and 76 seconds. A plateau within 0.035 for 14
   seconds aborts. These provisional gates reflect the manual traces.
   Current cannot prove a lap or locate a stopped car.
5. Require a new front edge at x 440–590 after at least 15 seconds and
   all four stages. It must travel left at least 25 pixels before renewed
   occlusion. Allow three seconds from reentry and 85 seconds total.
   Stop on first occlusion. A premature edge, missing target, lost edge,
   reversal or missed arrival ends the experiment. The separate approach
   never cruises and has a 115 mm displacement guard.
6. Keep requesting zero while verifying duty, electrical settling,
   continued occlusion, stable placement and camera rest. Allow five
   seconds for the stop. Both votes and release are required. Count a
   standing lap only on matching `lap_complete` outcomes. Record visual
   returns and interventions separately. A first view of the platform
   cannot supply an equivalent checkerboard crossing for a flying lap.

Keep both role logs, manifest, telemetry, experiment events, motion trace,
images, calibration and checkerboard records. Check revocation, no writers
and fresh zero independently. A subsequent start requires a known covered
pose, fresh writers and a new epoch. Preserve the failed session and resolve
any fault before another powered trial. Never replay recorded commands on
the live graph.

## Regression

Run `oasis_control/test/test_lap.py` with the control suite and
`oasis_perception_py/test/test_lap_panel.py` with the camera suite.
The control tests drive both roles using isolated clocks and synthetic
samples. Include the far-feeder dropout and return short of the board.
[Original Motor 06 recordings](train-motor-06-regression.md) exercise
the historical anomaly detector. Keep simulation, replay and physical
completion counts separate.

## Planning a covered departure

Both roles compute the distance from the registered rear panel to the
left exit on the same plane. Never carry a previous pixel's budget across
a handoff or camera move. For x 230–244 require 6–16 mm of observed
overlap with the left cell sightline, a registered panel at −30 to −20 mm,
75–95 mm to exit, and continuous support throughout the rest window.
L24 lost that edge under blue LEDs while the detector still said covered.
The fallback checks aligned ends above and below the stripe in one
exposure. It never projects a prior edge into a missing frame. Require a
stable hidden board before launch and distinct clear reports on departure.

Otherwise require x 245–605, an exit between −140 and
−85 mm, and a positive distance no longer than 225 mm. Above x 565 or
200 mm, also require x 530–605, 185–225 mm of expected travel and
continuous lower-corner support through the rest window. Check valid
source pixels beyond the edge to exclude the rectification seam. The
moving rear must then enter the ordinary x 400–500 zone while covered
within 90 mm, before leaving that zone to the left.

Allow ceil(1.04 × distance + 5) mm for projection sensitivity and edge
uncertainty. This is an engineering allowance under the registered
geometry. It does not measure track clearance. Verify both the scene
and the full route separately. For example, 222.36 mm calls for 237 mm
of observed travel. At 109.21 mm the allowance falls to 119 mm. Plan
for startup plus travel at 50 mm/s with the existing eight-second
ceiling. Once the camera resolves at least 3 mm of progress, use the
shorter of the previous deadline and remaining travel at 50 mm/s plus
one second. Retain all other progress, timing and electrical checks.

## Pickup loss and the handoff

Give both clients the same powered roster with `--motor 01` or, for
example, `--motor 01,06`. Both clients monitor the entire powered run.
For this fixture an open track reads about 115 mA at Station and 50 mA
at the far feeder. Require two distinct, fresh, same-stamp pairs 50–160 ms
apart in the 100–140 and 40–59 mA bands respectively. Require running
authority, signed request and ramp of at least 1.25 V, nonzero duty in
that direction and at least 0.85 V of fresh signed feedback. Recheck
these empirical bands if the meters, drive or load change.

Send cancel or withdraw on that second scan, even while coasting. Keep
the raw scans and both outcomes. No boost or powered confirmation retry.
L22 and L23 were open-load starts. L09 was stationary under load. One
feeder falling, silence, whine or an absence of travel cannot select
this handoff. An upstream open circuit can also remove the whole load.

Only attribute the paired signature to a sole known powered motor.
With several motors or an unknown roster, report aggregate loss only.
A confirmed individual observation can enter through `Pickup.individual`.
There is no per-motor sensor on this installation. Another running motor
can conceal a single dropout.

Both roles share a private `pickup.hold`. Emit one `pickup_handoff` event
per epoch after fresh zero request, duty and feedback, revoked permission,
no session or owner and a changed epoch. Verify physical rest before a
person reaches in. Keep the track fixed. Suppress a request if the car
has already been moved. Other protective stops require their own diagnosis.

For a covered start check both terminal logs and the released epoch.
Compare the same registered rear landmark with the settled failure pose.
Pass the new motion window to `issue_lap(..., experiment="flying",
reseated=frames)`. Require at least 24 exposures over two seconds, a
fresh end, gaps below 250 ms, spread at most 2 mm and change at least
15 mm. Exclude residual coast. Never substitute a clipped or missing
landmark. Both clients recheck the launch within 3 mm. Check pickup during
the ordinary ramp with two distinct loaded scans (far at least 61 mA or
Station at least 155 mA). Stop if still unverified by 2.1 s. Keep the
original motion, takeover, emergency and electrical limits in force.

## Recovery and repeatability

Use the registered landmark and board state together. Inspect the actual
exposures. A handle, the opposite rail and a clipped panel can all give
stable but incorrect coordinates. A clear board by itself supplies no
direction. Match the scene to one of these cases before selecting clients.

| Evidence at rest | Plan | Terminal condition |
| --- | --- | --- |
| Visible board, leading platform on the right | lap with clear entry | Positive approach until first occlusion, subject to the calibrated distance guard above |
| Visible board, verified trailing panel on the left, x 100–210 and X −95 to −35 mm | dock_left with clear entry | Negative approach until first occlusion, requiring at least 5 mm of progress and x ≥215 |
| Hidden board, actual trailing panel in the covered launch range | lap with covered entry | Single standing circuit and rest votes |
| Covered after verified pickup relocation | Normal launch with paired load check | Stop on loss or unverified load |
| Only a front landmark over the board, neither landmark, ambiguous identity, camera timeout or unresolved loss of load | No grant | Resolve the cause and re-establish the tracked pose |

For a close right arrival at x 365–399, require a registered front rail
21–38 mm right of center and a second landmark throughout the rest
window. Two horizontal strips of the body must agree on the offset
leading edge behind the platform. At x 371 the rail is about +24.7 mm.
The existing x 300 sightline limits powered approach to about 31 mm.
The first occlusion still requests a stop. Never count a recovery as a
flying crossing.

D08 drew sustained load without establishing progress at +2.20 V.
For a close approach, dock-v4 and covered-step-v3 use +2.95 V through the
1 V/s limiter. The two live roles require load verification by 2.1 s.
Taper to +2.20 V at 3 mm advance. Without that advance stop by 3.4 s
or 150 ms from reaching full ramp, whichever comes first. The measured
3 V cutoff remains in force. Outside the registered bridge approaches
keep the ordinary launch and circuit profile with 450/300 mA trips.

For the left approach use `train test dock_left` and
`train supervise dock_left` with `--campaign-start clear` and the same
mode, paths and recording options as above. Use
`issue_lap(inbox, grant, now, experiment="dock_left")` only for those
clients. The separate purpose record pins sign, writers and entry.
The left approach uses the Phase 2D uphill profile of −2.95 V until
5 mm of measured travel, then −2.45 V. Abort without that displacement
by 3.4 seconds from leg start or 150 ms from first reported full ramp,
whichever comes first. The previous 3.1 s deadline stopped D02 at
−2.856 V ramped. A successful uphill return produced a 454.7 mA Station
sample. Use the bridge profile below for dock-left-v4. The bound remains
five seconds, 1 V/s and the smaller of 110 mm or travel to X +15 mm.
Loss of camera, wrong direction, invalid measurement, missing progress,
contact loss or overload stops the attempt. Neither approach counts as
a circuit. The earlier −2.70 V recovery stopped with no travel despite
445 mA Station current. No automatic voltage search or follow-on launch.

For Motor 01, the driver and supervisor each check the bridge grant
against the same per-feeder RMS profile. Station warning and trip levels
are 450 and 550 mA. Far warning and trip levels are 180 and 210 mA.
A peak trip acts on one scan. With three consecutive elevated samples
on one feeder require at least 3 mm of net travel in the requested
direction since the first elevated sample. Stop on the fourth elevated
scan or 300 ms even with progress. Invalid samples, discontinuities and
hardware overcurrent still stop independently. The 150 ms stationary
plateau stop also applies below these levels. After sending zero, log
each channel's latest current, peak, scan time, elevated span and trip
along with phase, target and camera progress in `feeder_summary`.

These are provisional experimental thresholds. Six moving uphill returns
peaked at 454.68 and 168.51 mA. The stalled D1 run 05 reached 534.21
and 207.00 mA. The peak bounds allow short excursions across that observed
range. Replay trips on the third elevated Station reading, 509.51 mA,
after 203.68 ms with just 0.85 mm of apparent travel. The reported 2 A
system observation cannot set a feeder rating. Do not add RMS readings.
Keep the independent paired pickup-loss stop active throughout.

Re-arm only after both roles verify rest, release is observed, and fresh
neutral, zero and ownership checks succeed under a new epoch. A grant
cannot be reused. A stop on a straight outside the calibrated Station
view is not a local docking pose. Review Hallway and Falcon by exposure
time, retaining missing frames and separating moved camera epochs.

For offline analysis, use `train.fingerprint.template` with seconds from
the first visible exposure to first front-platform reentry. Pass exact
same-stamp meter pairs and fresh signed traction feedback to `Alignment`
in timestamp order. Its range is central model weight on reference time,
not a calibrated confidence interval or distance. Drop it on an idle
pair, invalid reading or gap. It cannot authorize travel or establish
a checkerboard passage. Compare completed circuits on camera-anchored
time independently of this electrical fit.

### Delayed feeder callbacks

Keep source, DDS receipt and callback times separate. The local feeder
readers can process a queued scan after the preceding scan's deadline
only if its recorded receipt was strictly before that deadline. Both
the scan clock and the monotonic deadline must agree. Missing or
contradictory timing cannot justify a late callback. Each new reading
still expires 250 ms after the earlier of scan and publication, even
if it sat in a queue. A decision that already found stale data remains
terminal. The two roles continue to check exact pairs, the 160 ms
scan interval and the individual load limits. This rule applies only
to local feeder readings. PS5 reports keep their independent checks.


### Cropped left end after a departure

On the registered Motor 01 boxcar, the foot of the trailing guard at row
404 was 34–39 pixels to the right of the upper side corner when both
were visible. Record the observed tip separately. Its side coordinate
is an estimate from the 37 px offset and the side-plane projection.
Never transfer this model to a different car or camera registration
without checking the overlap. A continuous left departure can transfer
from panel to guard only if they agreed on the preceding frame, both
the tip and its inferred corner move left by at most 50 px, and the
inferred corner remains within the observable crop. Preserve source
exposures and the via_tip and return_via_tip flags.

For a visible board and a witnessed stop at the left edge, seed the
flying camera at the guard foot. Check that the body is on its left.
Admit dock_left only with continuous evidence at x 43–135, projected
side X −125 to −82 mm and the same fresh rest dwell. Use the same
uphill launch, taper, time, current and direction checks. Cap travel
at the lesser of 110 mm and the distance to X +15 mm. A partial stripe
below x 100 must agree with the guard offset when both are visible. Require agreement with a newly observed panel corner to
within 5 px and 2 mm before accepting the panel. Once transferred, lose
that edge and both roles stop. A missing guard before transfer also
stops the maneuver. Never count a recovery as a return crossing.

### Contradictory board readings during rolling cruise

L18 saw an isolated hidden result in dark light while the Hallway camera
still showed the moving car on the wall straight. During established
off-camera cruise in route stages 1–3, with fresh vision and non-idle
paired load, record an unconfirmed board result and wait for the next
distinct detector report. A second hidden report stops the run. A clear
report discards the candidate. Repeated polling cannot confirm a result.
The existing freshness, contact, load and progression checks still apply.
This exception ends before the return sector and never applies at launch,
approach, docking or handoff. It cannot score a lap.

Review one approach at a time. An earlier covered observation invalidates
a later clear-to-covered edge in the same approach. Keep the original
observations and mark the disputed passage unknown.

### Registered wall-straight recovery

Use the separate `wall_return` purpose with a clear entry, one fresh
grant and two new writers. It can finish one return to Station. It never
qualifies a flying interval. A normal clear-entry dock, covered launch or
flying authorization cannot be reused. Keep the independent command,
E-stop, takeover, paired-meter, camera and analog protections in effect.

The Hallway recorder publishes `/oasis/hallway/boxcar_motion` as a JSON
String from the original 1920 × 1080 JPEG. See the Phase 2E.5 archive
for the L18 templates and calibration. Each sample carries exposure
`stamp_ns`, JPEG CRC32 `fingerprint`, boxcar center `x`, `y` and
normalized correlations `match` and `tag` with the registered body and
the stationary wall marker. The narrow start near (1012, 561) is specific
to this camera angle and boxcar. Re-register after moving the camera.
Do not project Hallway pixels into the Station millimeter coordinate.

Use fresh post-manual observations. Standby position changes invalidate
the old plan. Wait for a full neutral and zero window with no owner,
stable board state and independently observed rest. Select the maneuver
again from current measurements. Do not change purpose mid-grant. After
manual cancellation or B, retire the session. Never restart from a
remembered throttle, automatic release of an E-stop or an old lease.

The observed stationary body varied about one pixel. Both clients require
24 or more distinct observations over two seconds with at most three
pixels of spread. L11 and L12 traversed the 28 px window in about 0.4 s
at speed. Require four advances, 28 px of leftward travel and a loaded
response before transition from +2.20 V to +2.55 V. A stationary launch
still expires at 3.75 s. After handoff, require real paired scans in the
outbound corridor and subsequent far and returning changes within 3, 11
and 36 seconds. The L11 and L12 Station share was about 0.47 there, fell
below 0.42 in about five seconds and exceeded 0.50 about 31 seconds later.
Allow 58 s for this partial circuit including breakaway, with a separate
stop and rest window. Use fresh Station approach, optical handoff and
trailing edge for the final stop. Require both rest votes. Loss of the
Hallway landmark during launch invalidates the attempt. Falcon is optional
throughout.

A second start near (546, 640) uses its own registered template and the
slope 0.17 px down per pixel left. L11 and L12 covered 50 px in roughly
0.3 s here. Require that displacement before leaving the launch phase.
From this start, also require a far trough (Station share at most 0.36)
within eight seconds of departure. These are image coordinates for the
registered Hallway view. Recheck the reference if the camera moves.

On the return side of the S-curve, forward projects to the right in
Hallway. The registered center at (702, 711) advances about 40 px
horizontally and rises about 16 px in 0.6 s at cruise. Four reference
views of the same car along this curve handle the orientation change.
L11, L12 and L20 confirm this geometry independently of the R02
references. Require four advances and 40 px at launch, the near-far
feeder trough by 3 s, a rebound by 6 s, returning share by 25 s and
the Station stop within the 38 s return budget. Use a fresh grant for
a subsequent covered launch. Keep this partial circuit out of scoring.

In stage 3 only, Station current can level off as far current rises.
To corroborate a short picture gap, accept this pattern only with a
falling Station share across five blocks of five loaded scans, ending
in the observed 0.25–0.31 band. Require a drop of at least two points
overall and one point from the middle block, far current up at least
12 mA and Station flat or lower. The usual fresh scans, adjacent change
test and absolute recovery deadline still apply. Stop on lost evidence.

R03 reached the S-curve handoff only while coasting. Along the verified
bend, allow x 697–747 as a starting window, with six reference views.
Retain the 3.75 s breakaway check. Fifteen pixels over four advances
prove a start. Require fresh advances within 250 ms thereafter, with at
most one more second to reach the full 40 px. Only then can cruise begin.

### Covered reposition and disputed returns

A seam in the rectified image can resemble the end of the car. For
a covered correction use a separate covered_step grant with a pinned
side reference. The L21 pose at x 328–342 and 7–18 mm uses +2.20 V.
The uphill lip requires a stationary side at x 405–425 and 39–48 mm,
a supported front rail at x 365–399 and agreement on the 38–60 pixel
separation throughout the two-second rest window. Require the lower
corners to corroborate a rear beyond x 565 through x 605. Require a fresh normalized match, vertical registration
and continuous progress left under load. Stop at the first credible
rear that overlaps the side track by the observed 320–349 px separation.
Require both landmarks at rest before considering a new grant. Stop on
lost evidence, manual input or 75 mm of powered travel. This move earns
no circuit credit.

During optical handoff a single clear sample between hidden frames
disputes an arrival. Keep the crossing out of the streak and continue
only with fresh moving evidence. A second distinct premature clear
remains a fault. For offline scoring, the third exposure may establish
continued leftward motion from the preceding exposure by tracked flow
when the leading rail has left its calibrated range. Preserve every
original exposure and visibility report.
