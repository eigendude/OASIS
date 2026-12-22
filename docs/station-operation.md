# Supervised Station operation

This is the foreground interface to the installed Station conductor. Check
the active control release and its installed route index before using it.
An unpacked overlay, a successful preview or an old recording grants no
permission to move. Installation is a separate maintenance operation.

## Operator on the Mac

Use the installed Mac wrapper and matching Station release. It marks
both hosts and connects to `oasis-station` once. The two passive checks
are available without a source checkout.

```bash
~/.local/bin/train status
~/.local/bin/train prepare
```

Status is one read. Inspect present endpoint, ownership, pending work,
supervisor, B, faults, timer, volts and source ages. Session and result
fields can describe an earlier run. Prepare checks the ordinary lap against
current state. It makes no reservation, starts no recorder and stores no
approval. Every operation selects its own exact digest and previews again.
An installed route is required even with the research workspace offline.

Before any start require fresh explicit authority for that one operation
and immediate operator attention. Match the installed equipment and
topology, inspect the free route, containment, contacts and feeders, check
exposure and independent source stop, and keep a recognized neutral
DualSense with B ready. Follow the reviewed installation restrictions.
The flag attests to these checks. Software cannot establish physical
clearance or prove a human is watching. Remain present throughout. Never
queue, detach, loop, retry or resend a start after interruption.

| Foreground command after clearance | Meaning with the reviewed Motor 01 installation |
| --- | --- |
| `train lap --attended` | One departure from rest, short transition, first forward return and automatic park. Use this for “do 1 lap”. |
| `train lap --pwm 59 --attended` | One physical circuit at the installed fixed count. |
| `train laps 5 --attended` | Anchor then five timed flying intervals at the installed default, followed by a return and park. |
| `train laps 5 --pwm 89 --attended` | Same timing definition with a reviewed acceleration sequence and an extra approach circuit. |
| `train observe 3 --attended` | Three physical circuits including transition and park. This is a moving observation. Use the separate electrical observer for stationary acquisition. |
| `train park` | Ask the active routine to return at the next permitted transition or passage. From idle only verify a stationary park. |
| `train stop` | Cancel the pending or active local sequence. Check the resulting owner, timer and both taps. Manual control has its own release and B. |

The manifest limits counts, PWM and combinations. Omission selects the
installed default. Unsupported keys fail. `--research` on a moving request
requires the full recorder, microphone and ten-second pre-roll. A timed
run counts intervals between consecutive
qualified rear crossings after acceleration. Its anchor and final return
are additional travel. A park acknowledgement reports a request, never
completion. Check the original foreground result for actual completed
laps, verified zero, recording closure and direct parked position.
Start on the pad retains the independent **reverse checkerboard** mode.

Use B immediately for unexpected motion, loss of drive, obstruction or
danger. Use independent source control if needed. Ctrl-C, closed SSH,
takeover, a missed renewal, fault or lost electrical sensing ends authority. A client
can lose contact before it can report the outcome. Check Station. Never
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
pending reservation and journal. Inspect and reconcile before a new
autonomous request. There is no retry, extra pulse or increase in PWM.

The ordinary attended client distinguishes continuous visible rest at the
origin from a reversal or a stall after travel. The owner corroborates the
typed failure against the installed departure leg, confirmed timer, direct
samples across the stall interval, current electrical limits, deadlines,
recorder and supervision. It checks queued observations too. The existing
rest spread, support and gap limits apply. A stationary start alone does
not identify an electrical or mechanical cause.

The owner releases the lease and commands zero on that decision. During
the one-second tail a matching foreground status carries console attendance
without granting traction. The same mapped stop input must remain live.
The owner continues checking direct rest, Timer0, both taps, differential
and paired meters. Lost supervision, invalid feedback, failed withdrawal
or new motion invokes protection. B can always engage, including during
withdrawal and handoff. Even a stale B report can engage but cannot clear.
Unknown failure codes, running stalls, reversals, unconfirmed departures
and recorder-backed research withdrawals stay protective. No automatic
path clears a stop. Deploy the Station decision client and owner together.

## Camera evidence

The observer decodes and fits off the input executor. The owner reads
nonblocking datagrams. B engages and attempts zero from the input
callback independently of the observer, client and console. A dead
observer, invalid decode, conflicting source clocks, invalid calibration
or ambiguous camera publishers invalidate optical evidence. None directly
withdraws traction. Camera info and images each need
advancing source stamps. Each keeps a separate wall timestamp for the
last advancing packet delivered within the 15 Hz correspondence window
(three frame periods). A delivery outside that window cannot update the
timestamp. The stream is marked unavailable after one visible stall interval
(0.5 s) without such progress, including while draining old packets.
The owner and client check the same image progress timestamp. Polls
cannot advance it. Exposure age remains available for diagnostics.

Every valid rear fix and its conditional fit refer to the exposure.
A clear view or occupied image without a direct rear provides no fix.
Gaps discard partial crossings, motion history and brake fits. If a
passage might have been missed, reacquire an anchor before timing
another lap. During any outage the owner keeps enforcing electrical
source health, ownership, the controller and all deadlines. The client
continues time-based holds and waits for supported measurements for
departure, crossing and parking decisions. A pending park request stays
pending. A stall, reversal, early return or unsafe braking margin on
valid observations still withdraws.

No outage pauses or extends a leg. The next progress deadline runs from the earliest
supported crossing time. Include both outer bracket uncertainties when
testing minimum separation. Reject a delayed bracket if another passage
could already have occurred. No missing lap can be inferred.

Admission and rest require direct evidence within the installed rest
interval. Departure uses measured displacement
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
management wrapper and `replace.sh control RELEASE FALLBACK` for a
separately authorized activation. Preserve the live directory, stop file,
accounting and split services. Verify the running child, sole endpoint,
neutral, B state and continuously fresh electrical and camera observations.
Only then link the Station command to `RELEASE/train` and check status
and passive prepare again. Revalidate all after a release or equipment
change. On failure use the matching prior control release and restore
its CLI mapping or leave the new command unavailable. An older owner
without operation version 1 cannot accept this interface.

Once attendance is established the client reserves the full plan plus
one second in `operation.pending` before acquisition. A successful run
moves it to `<session>/reservation.json`
beside the ordered numerical `owner.jsonl` and `park.json`. Research also
keeps client events, recorder counts and the microphone index. Its
reservation locates bulk files in private volatile storage. Inspect and
verify these promptly. Preserve
numerical evidence and review retention before reclaiming RAM. Check the
prior exposure record, including earlier generations. No cooling or
unused time is credited. A pending file after interruption blocks another
start. Reconcile the booking, recorder, owner, equipment and withdrawal
before maintenance archives it. An incomplete capture stays incomplete.

Stage a matching standalone console on the Mac with
`oasis_tooling/scripts/station/install-client.sh NEW_ABSOLUTE_DIRECTORY`.
Verify the two-file manifest there and compare the console to the source
of the release. Keep the old link target. Atomically switch the local
`~/.local/bin/train` symlink to the new directory's `train` file and
check both passive commands. The launcher marks the local shell and
Station. Preserve the two marker installations on rollback.

## Which mode to use

For a routine supervised request use the installed command directly once
the installation and current clearance are established. No checkout,
dataset, new route, rebuild, pre-warming command or extra recording is
needed. A stale command link after another rollout can point at a different
owner. Check the effective service overlay and the installed release
when recovering. Preview checks version, exact digest, local calibration,
direct source health and origin. It cannot replace human inspection.

**Ordinary.** The foreground console starts one SSH session and one
Station decision client. No microphone, archive reader, extra participant
or new ROS subscription starts. The owner requires the matching pending
booking and an actual console receipt less than 200 ms old. A renewal
cannot extend that timestamp. Each dispatch is also limited by command
age, the previous write, the decision clock, electrical freshness and
the active exposure. The 250 ms independent Uno watchdog is unchanged.
The owner checks the six original electrical readers and recent local
state, uncertainty and joint publication against the recorder's 215 ms
progress interval. Camera source and calibration checks use the
[camera contract](#camera-evidence).
Direct camera and electrical source clocks remain independent. The local
publication check cannot attest to delivery at another subscriber.

The Mac sender uses a monotonic 50 ms schedule. Output can wake the
sender early without producing extra pulses. It skips missed periods
and stamps each write with the actual wall clock. A blocked foreground
sender cannot generate attendance elsewhere.

While one ordinary request is outstanding, the same decision thread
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
is checked after withdrawal. An interrupted console may leave only the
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

The conductor is the sole writer. The console requests the current immutable
request, verifies the equipment and calibration and sends ordered decisions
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
| Hardware and protocol, local authority | 100 ms command age and 250 ms renewal, input, electrical sensing, writer and independent MCU watchdog limits. Separate clock shift limit 50 ms. Nominal 25/30 Hz electrical sources with maximum adjacent gaps 65/55 ms. These are individual gates, never a bound on stopping distance. |
| Statistical uncertainty, source and relays | [Measurement contract](station-measurements.md) defines units, paired scatter, clocks, quality, source support and covariance. Electrical history uses 25 scans and 30 reports, panel fits use five exposures. Unknown covariance remains unresolved. Retain joint pairs and source times through the journal. No ratio, population center or confidence score vetoes dispatch. |
| Empirical observation, crossing module | 2 mm registration allowance and 80 mm/s² interpolation curvature over at most 1 s. Enlarge the outer crossing brackets at both ends. Exposure reuse and registration bias remain shared. These allowances are conditional, separate from sample SD. |
| Operational policy, ordinary modes | Motor targets 7.30 V nominal, 8.45 V maximum with X. Normalized triggers and Child sticks ±1, command zero tolerance 0.001. Stable neutral ≥250 ms in both clocks. Kodi scan 1 Hz with a 2 s lifetime. Person Cruise threshold right third, loss delay 0.1 s and unique Kinect frames with DDS freshness. Start reverse profile uses 3.905 and 3.976 V for 0.2 s each, 0.2 s hold then 2.5 s to 6.59 V. See [PWM contract](motor-pwm.md) and `input/park_mode.py`. |
| Operational policy, console | SSH connect 5 s, READY 6 s, initial pulse 1 s, 50 ms console cadence, accepted pulse age strictly −50 to +200 ms and gap below 200 ms. Bound reads to eight 1024-byte chunks and 2048 buffered bytes. Abort entry after 3 s or 15 s with 10 s research pre-roll. Two seconds for console exit and separate final rest check. No reconnect. |
| Operational policy, service | One-second local socket timeouts. Up to 16 camera and 16 command packets per update, 4096/16384 bytes, 65536-byte reply. Eight recent pairing keys and 256 queued owner records. Camera restart delay 10 s while unleased. Check withdrawal after 50 ms and retain a 1 s tail. Journal failures and overflow terminate. |
| Operational policy, recording | Floor 2 GiB each on disk, RAM filesystem and available memory. Discovery ≤30 s and heartbeat age <180 ms to enter. Event plan ≤420 s, client reserves final second, terminal wait +10 s, audio/native budgets +40/+45 s. Native queue 32 MiB or 512 packets, audio 512 blocks. Failed client checks after 1.2 s, audio join 6 s, native wait 8 s then termination wait 5 s. Finite step studies retain their separate 90 s limit. |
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
