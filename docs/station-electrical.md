# Station electrical acquisition

Read the [wiring and isolation procedure](station-traction.md), [measurement
contract](station-measurements.md) and [PWM path](motor-pwm.md) first. For installed
rolling stock see [supervised operation](station-operation.md). Positive
output in this electrical procedure requires a clear,
contained installation, all rolling stock removed, a present supervisor
with a live neutral DualSense and B ready, independent source control and
specific clearance for one finite plan. A preview cannot supply clearance.

## Installed interface

Use the release-local `./electrical status` for inspection and
`./electrical observe --seconds 20` for passive recording. Both work
without any research directory. The operator stages a reviewed JSON file
as `$OASIS_STATION_DIR/plans/<sha256>.json` with mode 0400. Use its
lowercase SHA-256 as the argument to `./electrical preview --plan DIGEST`.
Compare the complete response with the approved request, installed
equipment, stop state and actual wiring. Staging data never grants
clearance. Keep the directory private to the management account. A digest
detects edits and is no substitute for access control or human approval.

The request has an equipment identifier matching the installation,
a topology string, a basis describing provenance and scope, steps as
integer [forward PWM count, milliseconds] pairs, and an explicit stops
object. Extra research metadata is retained verbatim. Required stops are
listed below. A missing field prevents admission.

| Field | Meaning |
| --- | --- |
| rail_v | Maximum indicated forward differential mean in V |
| irms | Require `ACS37800-IRMS-uQ16/3` in stops and in any aggregate policy |
| branch_a, branch_v | Exclusive RMS current stop in A and inclusive RMS voltage maximum in V, each raw and filtered channel |
| idle_rms_v, idle_after_s | Maximum RMS voltage at zero in V and withdrawal delay in s. Use null voltage only where meter placement precludes that check |
| supply_v, bandgap | Inclusive two-element indication intervals in V and ADC codes |
| reference_fraction | Maximum fractional change of bandgap indication from entry |

Keep sequences, study restrictions, scientific rationale, acquisition
orchestration and analysis in the research workspace. A new reviewed
sequence needs no software replacement. Caller-supplied restrictions
cannot change independent platform checks. The conductor rereads and
validates the exact staged request and compares the entire effective
plan on entry. The station-local client records and renews supervision.
Only the conductor schedules and writes transitions.

The optional `--pre-roll SECONDS` on observe or run sets a minimum
passive recording lead-in within the existing 30 s discovery budget.
The default is zero. The journal records the requested interval. During
discovery a prospective writer monitors local status without a lease.
A stop, a service replacement or another session invalidates the preview.
Loss of the neutral supervisor or a fault also prevents acquisition.
Discovery samples remain in the recording, separate from the owner
journal. The first queued batch still participates in the decision.

For one explicitly cleared operation the foreground `run` action takes
the digest and `--clear` with the exact topology from preview. Use
`./electrical stop` for local cancellation. B takes priority and persists.
Nonneutral input cancels a lease without starting a mode. Require fresh
neutral and a new press after release. Verify demand, programmed state,
both unsuppressed taps, applicable meters, faults, released authority and
absence of pending work. Never resume automatically or clear a protective
hold in software. Keep electrical isolation separate from commanded zero.

## Ownership and evidence

* The normal conductor remains the sole writer. StationInput handles the
  existing manual controls and ordinary parking independently of recording
  and endpoint availability. Keep person-triggered cruise disabled. B
  survives service changes through the private state directory. The staged
  override keeps its legacy filename and data location to preserve the
  existing installation. OASIS_STATION_DIR enables a service, never a lease.
* StationService polls a local datagram socket on the serialized callback.
  Its private directory and advisory lock prevent competing services. Status
  distinguishes manual_owner, autonomous (lease), supervisor, estop and
  pending. A session can remain pending for the withdrawal recording after
  ownership ends. Last session fields in idle status are historical.
* Experiment checks fresh renewals, source clocks, queued feedback, alarms,
  limits, evidence and reader health. Sequence anchors visit boundaries at
  one monotonic epoch. In the last 50 ms (250 ms lease less two 100 ms
  dispatch intervals), a redundant renewal can race the transition. Where
  the previous write covers the boundary plus a dispatch interval, the
  callback checks authority and feedback without writing or extending
  the lease. Changes still require a fresh dispatch within 100 ms of
  the boundary. Only the live callback dispatches through the ordinary
  StationManager. Centered millivolt bins round-trip through Float32 and
  the bridge. A zero write is issued on release. The independent firmware
  watchdog remains necessary even when the host cannot execute cleanup.
* Decode Timer0 with train.programmed.programmed. Check direction, WGM,
  COM0B, OCR and watchdog state before using (p + 1) / 256 for intermediate
  forward output. A digital endpoint can retain stale OCR. Use paired
  sample times for ADC and timer and independent exact stamps for raw and
  filtered meter pairs. Use the first wholly supported programmed aperture
  after a dispatch as evidence of response. It is not a serial ACK.
* The joint Uno row adds the original snapshot, firmware_reported and
  unsuppressed tap_v. Preserve the two ten-sample sums and squares,
  aperture, floor flags and covariance. ADC typical allowances are
  separate from measured dispersion. Quantization and shared gain errors
  do not average away. For L = p + 1 − 256 V/U, propagate the covariance
  of V and U using gradient (−256/U, 256 V/U²). Report switching, wiring,
  common-mode, reference and timing ambiguities separately.

## Platform checks

The Station command cap remains 8.45 V in the calibrated command scale.
Firmware and bridge freshness remain authoritative. Keep the same-host
100 ms dispatch and 250 ms lease budgets. Zero endpoints, distinct
consecutive visits, dwell longer than a lease, and the 3–60 visit,
90 s recorder bounds constrain this interface. A visit boundary cannot
be delayed by a full dispatch interval. Freshness is checked for each
source and each complete meter pair. At 25 and 30 Hz the 65 and 55 ms
gap screens leave room for jitter below one missed period. Check entry
queues in order, including split meter pairs. Earlier observations can
veto admission but cannot prove post-acquisition zero.

The [driver input range](https://www.pololu.com/product/755/specs)
and full-scale headroom of both tap converters constrain observation
of a stuck-high output. Check the [ATmega328/P bandgap](https://docs.arduino.cc/resources/datasheets/Atmel-42735-8-bit-AVR-Microcontroller-ATmega328-328P_Datasheet.pdf#page=370)
for coarse plausibility using the 1.0–1.2 V reference and a conservative
4.5–5.5 V supply range. The common Station 50 mV telemetry zero band
applies to unsuppressed taps and signed feedback. Check the inactive
tap and signed response after a lease. Retain gross and clipping checks
on every acquisition. These checks cannot establish absolute accuracy,
thermal safety, independent interruption or acceptable loaded operation.
Do not subtract measurement allowances from protection limits.

## Capture and recovery

Use the exact installed release and calibration. Stage from a verified
archive with REVISION and SOURCE.sha256 or a clean checkout on Station.
The station tooling's stage.sh takes a fresh directory, calibration source
and compatible PyAV directory. Check SHA256SUMS and loaded libraries,
exercise test_station_modes and test_experiment with installed imports
and stub ROS outputs, then stage the [control transaction](motor-pwm.md#station-software-replacement)
with the verified inverse. Preserve the live bridge and PID 1 descriptor. Inspect
systemd children, the active environment, single endpoints, current
feedback, HUD, camera and both meters. After a shared supply shutdown
repeat these checks on the new boot, including meter readback and stable
camera watchdog. Check pending OS jobs and I/O pressure before capture.

Every capture prints the private session directory. Retain events.jsonl,
owner.jsonl, reader.log, raw/*.cdr and microphone/audio.{pcm,json,jsonl}.
Each v2 little-endian header is `<I6q`, payload length followed by take
wall and steady clocks, DDS publication and reception clocks in ns, and
publication and reception sequence numbers. A missing reception sequence
is recorded as −1. The bytes that follow are the original serialized message.
Keep payload stamps distinct from take times. Compare native recorder coverage
to the owner ledger on the intersection of source support. Report edge
losses, camera intervals, microphone block continuity and packet loss separately.
The native take loop sends its monotonic time in ns to the client over
a private local datagram socket. Failed sends invalidate capture. The
client uses the older of that timestamp and microphone progress and
records both clocks. An interrupted capture requests a protective stop.
A deliberate operator stop retains its separate cancellation reason.
The native FIFO holds up to 512 packets and 32 MiB. Capture failure is
independent of the physical outcome. Preserve a late microphone close as
incomplete even when all samples can subsequently be recovered. Never drive
to replace a lost recording.

## Supervised event routes

A loaded operation uses a separate event contract. Use a reviewed
Station-local client with the same preview digest, discovery, attendance,
generation and topology checks. The JSON replaces steps with route
(an ordered array of integer forward counts with zero only at each end)
and seconds (whole operation including preparation, up to 420). The
research client passes a decision callback to capture. The [ordinary
client](station-operation.md#which-mode-to-use) sends the same decisions
with explicit console receipts and an ordered owner journal. Generic run cannot drive
a route. No external software is imported into the service.

At each renewal the client returns an index or a protective withdraw
reason. The owner accepts a hold, one advance, an early transition from
positive drive to the penultimate setting, or terminal zero. It checks
writer authority, electrical support and confirmed timer response before
advancing. Camera outages invalidate optical decisions while the active
leg and its deadlines continue. The client must check visible rest, progress and
loaded conditions. Each reply includes the new raw feeder and optical
rows. The owner journal preserves the decision and clocks. Research
also archives the client replies and independent streams.
Only the owner dispatches. A missing renewal never issues another drive
command. Late decisions, lost clients or protective stops end the lease.
An ordinary terminal zero releases it immediately and retains the one
second withdrawal trace. Verify physical rest independently.

Observation also supports 420 s. Reserve 30 s for discovery, 10 s for
shutdown and another 5 s for the native reader. Check disk headroom,
native closure and microphone coverage before relying on an archive.
Timed sweeps retain the original 90 s limit and unloaded scope.

For a slow system disk, the client can use OASIS_CAPTURE_DIR pointing
to an absolute, private local directory. Size it before admission.
The client creates its numbered session there and prints both paths.
Only the owner journal remains under OASIS_STATION_DIR. Client reply
sockets use the capture directory too. Compare source times across
the two journals. After closure copy the complete client directory
alongside the owner journal and verify hashes before releasing storage.
A RAM filesystem can lose evidence if power fails. Preserve the B
latch on durable storage and never delay a stop for recording.
