# Station native contact and request scheduling

This build has no motor publisher, serial port, command socket or code to
clear a stop. The resident remains the sole authority for signed readback,
origin, independent rest and travel, electrical protection and zero closure.
Never use the shadow as a watchdog writer. Its checked-event inputs
summarize those prerequisites, so even exact optical or lease replay cannot
qualify it to replace the resident.

Build with CMake, C++17 and the same OpenCV as the installed camera.
Run CTest. For a private Station overlay, compile camera_ros patches
through 0012 plus 0014 with this directory on the include path and
`-DOASIS_NATIVE_PLANES`. Set OASIS_STATION_PLANES to a private, writable
runtime directory in the camera service. Leave it unset to disable the tap.
Never reuse a mapping across restarts. Match the ring layout and protocol
across both releases. Only one reader can acquire a live ring. Restart through the
maintenance coordinator after a reader crash.

The libcamera completion signal timestamps the request. Each worker consumes
one notification before touching a completed buffer. A timeout or a status
change cannot substitute for a notification. Shutdown cancels outstanding
waits. A missing timestamp still fails the original copy check.
The worker validates metadata, synchronizes a read of the existing mapped
DMA-BUF, copies the active full-range Y, U and V rows, then ends that read
before encoding. Contiguous I420 with one or three planes sharing one fd
is required by camera_ros. No worker owns the request after return.
Four slots bound held copies. A full ring drops the incoming copy and
increments a counter. Ordinals count offers, including failed copies.

The Station tap records libcamera frame status before publication. Only
FrameSuccess reaches image, CameraInfo or video delivery. An initial run
of up to six explicit FrameStartup buffers can be discarded if request
and sensor indices start at zero and agree with their raw ordinals.
Keep their timestamps and metadata in the v3 proof, including the first
seven records across wrap. Never interpret startup as a clear observation.
Any error, cancellation, invalid startup or subsequent startup status in
a completed request fails that offer. The reader ring stays at v1.
Request workers can finish out of order. Always inspect sensor sequence,
generation, sensor timestamp, exposure and continuity separately.

The independent detector checks the full calibrated search and grid on
every image. It uses Y on the grid and colour in the 130-row strip and
projected grip windows. The compiled calibration is digest pinned. A
placement estimate is not a standard deviation. Absolute covariance and
sensor row timing remain unknown. Consumers must verify installed
intrinsics, crop, survey, registration and camera generation separately.

## Installed path

The 30BR split installation pairs camera edb8ac0c5 and control 614faa12b.
The reader gained a bounded reorder wait without changing the slot layout.
The 30 Hz IMX219 path keeps full-range 640 by 480 I420 and the existing
8 Mbit/s V4L2 H.264 feed. OASIS_STATION_PLANES points to the camera's
private /run/oasis-station-planes. The control environment sets

    OASIS_STATION_OWNER_CPU=3
    OASIS_STATION_TIMING=1
    OASIS_STATION_SUPERVISOR=$release/native/libstation_supervisor.so
    OASIS_STATION_STREAM=$release/native/stream.py

Expand release paths when generating the service environment. An optional
OASIS_STATION_CAPTURE_ONCE names a new directory for bounded first-run
tracing. A restart skips an existing directory. Independent recording
remains necessary. Check the actual units, maps, affinity and child
processes after any guarded replacement.

The resident starts stream.py through its camera observer. The C++ optical
worker reads the original planes. The relay passes local observations and
publishes compact best-effort /station/optical/contact messages. A match
uses the exact camera header, camera identity and calibration with the
registration and grid checks. Accepted original observations avoid a
second decode. Retain the checked video fallback and distinguish absent
observations from valid negative evidence. No remote acknowledgement
participates in the lease.

The control observer can also use an exact, continuous native Grid
rejection when the worst corner exceeds 2 px and the minimum signed
contrast is at most −20 counts. This uses the alignment tolerance and
the reverse of the required print contrast. The original must carry
no position. The observer emits an invalid view with unknown occupancy
for that exposure and retains the residuals in camera_timing.native_grid.
This cannot advance camera progress. A gap, absent result or borderline
grid still takes the checked video path. Re-evaluate every exposure.
The compact ROS stream, recorder and native detector remain independent.

The resident readiness thread waits in station_request with the GIL
released. It coalesces notifications until the owner drains the socket.
The owner checks deadlines between executor callbacks and can take one
extra opportunity between ordinary 50 ms turns, spaced by at least 25 ms
from the preceding turn. Keep the original client stamp before serialization.
Measure through evaluation, including intervening source checks. The
existing resident still checks electrical evidence and owns all actuator
decisions. The native monitor and predictive timing tests have no command
authority. Independent operator stop, ownership, the 100 ms dispatch
deadline and the 250 ms firmware watchdog still apply.

In the 604 s unpowered 30BR comparison, 18,100 unique exposures gave
29.973 Hz. All compact payloads arrived at the downstream probe. The
406 settled resident status decisions reached 33.542 ms at p99 and
48.516 ms maximum. Five settled passive turns exceeded 100 ms. The
independent monitor refused ten lagged inputs. Neither status timing
nor mock renewals certify powered operation. Keep startup failures,
stale observations and monitor refusals visible. Recheck admission
for each attended movement.

## Isolated recording and replay

Run relay.py with the binary directory, live ring pathname, new output
directory, duration, archival offset and archival duration in seconds.
REVISION must be next to the binary directory. For disconnected replay use
`replay:/path/to/raw.i420` in place of the ring in an isolated ROS domain.
Never publish replay to production. The optical child sends compact fixes
directly to station-shadow on a private message socket. A second socket
feeds best effort ROS diagnostics on /station/optical/contact. A bounded
writer retains raw frames and timing independently. Loss invalidates
completeness. A status of 12 after the optical worker closes is the
expected terminal disconnect. B and the authority remain independent.

The version 1 archival format is little endian. Each raw.i420 record is
256 bytes of Exposure fields in declaration order followed by 460800
packed bytes. events.bin contains 512-byte records decoded by relay.py,
including original clocks, quality, archive index and delayed video timing
for the explicitly identified earlier frame. A negative index means no
raw bytes. delivery.jsonl retains distributed messages and local supervisor
replies. Check independent counts and SHA-256 before archival closure.
Map video by the exact original header timestamp in the same epoch. Never
count native and decoded views twice. Keep rejections and unmatched rows.

The supervisor accepts only inherited descriptors for commands, stop and
optical events. All messages have fixed lengths. An active trial uses
validated event envelopes, original monotonic ns and a fixed reservation.
It withdraws on stop, changed identity, stale or missing inputs, invalid
flags, queue failure, disconnection or expiry. Idle optical monitoring can
report a rejection and reacquire. Active faults are terminal. A poll
timeout can only withdraw. No autonomous renewal is generated. This
conservative prototype does not implement mission admission, signed
sensor verification or commanded motion. It does not change the resident
225 ms admission, 200 ms operational optical limits or firmware watchdog.

## Passive electrical and timing qualification

Set `STATION_ELECTRICAL_ROS=ON` in a sourced ROS overlay. The extra
`station-electrical` process accepts inherited local descriptors for
inquiries, cancellation and original optical observations and a new output
directory. It creates eight passive DDS subscriptions. No activation,
renewal or command is possible in this mode. Only the installed resident
can own the actuator. A separate single-writer join processes the original
scans, both meters in both domains, conductor and uncertainty. The reader
requires the Station little-endian CDR layout and the current A2 acquisition
profile. The comparison uses the campaign's unpowered limits. A different
profile needs independent policy and calibration review.

Each source retains publisher identity, sequence, source, receipt,
notification and take times. A notification may cover multiple takes.
A four-channel meter join and a two-channel ADC join require exact original
stamps. Only samples preceding a partner's first discovery can fall outside
common coverage. Preserve those rows. Every subsequent discontinuity,
invalid packet, generation change, inconsistency, excursion or overflow
latches a fault. Only a new process starts a new session. A separate worker
writes the complete original serialized packet and decision traces.
`input.bin` holds fixed-size Record values. `decisions.bin` holds eleven
signed 64-bit integers per inquiry in host order, giving ID, sent, wake,
receipt, begin, snapshot, decision, CPU, issues, version and verdict.
All local instants use monotonic ns. Source and DDS times use Unix ns.
A full trace queue or incomplete closure invalidates the comparison.

At initial discovery prioritize lagging members of each stamp join.
Eight DDS histories of 64 plus 128 further versions bound the intake.
No common stamp means no complete evidence. Preserve expiry and loss
checks through startup. The supervisor drains at most 32 immutable
versions per inspection and refuses a remaining backlog. It checks original ages again at decision.
The independent stop descriptor has priority over intake and predictions.
The local prediction API accepts only earlier monotonic cuts for the same
owner, reservation, generation and latest optical timestamp. It cannot
renew a lease. The separate station-timing executable measures that clock
and decision path with no command output. Use one fresh process per trial.

The replay command reads fixed Packet records on stdin. Use idle to flag
nonzero readback and history to retain historical transitions. The bridge,
the resident's individual interlocks, the signed transition and terminal
verification, and the independent recorder remain necessary. Acquisition
and timing evidence alone cannot replace any of those checks.
