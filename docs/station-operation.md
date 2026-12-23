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
takeover, a missed renewal, fault or lost sensing ends authority. A client
can lose contact before it can report the outcome. Check Station. Never
treat a transport result or a timer count alone as evidence of rest.

B engagement takes priority, even for a reordered fresh report. After a
trip resolve the cause. Acknowledge only with fresh neutral after the trip
then a new B edge alone on the same mapped controller. Release to fresh
neutral again before a new command. Holding B, delayed input stamped at
or before the trip, device replacement and restarting the service cannot
supply that sequence. Never delete the marker to rearm.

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
The owner checks the six original electrical readers, both camera
publishers, current calibration match and recent local state, uncertainty
and joint publication against the recorder's 215 ms progress interval.
Direct camera and electrical source clocks remain independent. The local
publication check cannot attest to delivery at another subscriber.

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
| Hardware and protocol, local authority | 100 ms command age and 250 ms renewal, input, sensing, camera, writer and independent MCU watchdog limits. Separate clock shift limit 50 ms. Nominal 25/30 Hz electrical sources with maximum adjacent gaps 65/55 ms. These are individual gates, never a bound on stopping distance. |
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
recorder discovers only Station's sources and requires all eleven.
