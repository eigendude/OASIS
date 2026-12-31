# Station optical v1

This is an opt-in private integration. The default reader has no analysis
worker, travel dependency or new ROS entity. Build this directory separately
with CMake and CTest. The shared replay library contains the same reader
body and detector. It cannot claim a live ring or send a supervisory event.
The checked-in detector pin remains in force. A study requiring another pin
must use a separate source copy.

## Data path

1. The camera completion callback timestamps the original libcamera
   request. The V4L2 H.264 encoder can use its DMA-BUF. Separately,
   Tap::copy synchronizes the mapped buffer for CPU reads and packs active
   Y, U and V rows exactly once into a four-slot ring. Keep the original
   stride, crop, frame number, exposure duration, sensor time, request,
   ready and completion times, counters and generation. The packed Y stride
   is 640 bytes. Never use the DMA stride on that packed view.
2. The sole station-optical process launched from stream.py takes the
   oldest ready slot. Keep its bounded reorder policy. Worker::process
   runs station_detect once. It checks the print grid on Y, converts only
   the detector strip and grip samples, and reports panel pixels, side and
   wheel contact. It submits the same supervisor event, direct owner record,
   telemetry record, archive and encoder ledger as before. The default
   template argument ends there. The 512-byte record stays unchanged.
3. In the optional composition the final noexcept callback invokes
   Pipeline::offer once. One slot and at most one item in progress, no
   producer waits or heap requests. Copy a 96 by 96 luma patch only for an
   eligible panel. An overrun invalidates queued and in-flight results.
   A consumer never retains the ring slot, camera request or DMA address.
   Release storage under the same owner as before.
4. A separate consumer takes the record, obtains an independent observation
   for precisely that image and calls complete with the corresponding
   positive process-local handle, expiry and current ROS ns. A local handle
   denotes one immutable full binding. It must change whenever a source,
   lens, calibration, placement, camera or track revision changes. Use zero
   on unavailable evidence. Retire the pipeline on a source change or bump.
   A delivery gap drops continuity and confirmation. A prior pending
   position is never extrapolated.
5. registration.Monitor accepts the owner's Monitor and Pair and checks
   both paths. Match an independently supplied original writer and boot,
   full exposure, calibrated projection, current proof and time validity
   before assigning a handle. A failed check retires that held series.
   PoseStream is camera-only. Recovery.propose uses separate stationary
   exposures. HeldCheck requires disjoint independent confirmation.
   A proposal never approves itself. No algorithm here adopts any proposal,
   clears a stop or restores motion authority.
6. Use packet on the analysis thread. Recheck current and both expiries at
   delivery. A failed send_once or delayed result cuts continuity with
   interrupt. The stream uses a network-order 32-bit length followed by
   1 to 32768 bytes. Configure both socket buffers for at least one full
   record plus prefix. A partial write retires the link. Only the separate
   relay can block in receive. nodes/optical.py translates opaque bytes
   at the boundary. No launch entry is supplied.
7. The receiver pins the ROS writer separately from the original writer
   and compares the exact canonical basis. An independent current proof
   cache keyed by the endpoint SHA-256 must still support both frames.
   A received packet cannot populate that cache. Intake checks the last
   accepted endpoint byte for byte before admitting a pair. Unknown,
   changed, repeated, expired and malformed evidence produces None.
   Use the original expiry on delayed use, issue a withdrawal on a gap
   or loss of support and retire the instance on rebind. Do not wait for
   another message to expire old evidence. A newly eligible endpoint
   can start another pair but cannot fill a missing interval.

The private integration uses a read-only mapping of retained frames for
the provider. The reference visibility API needs full BGR and the approved
pair check needs independent decoded evidence. The study performs that
conversion on the analysis side and joins the retained decoded verdict.
A live monitor needs an independently reviewed bounded input for its
own print, sleeper, color and rail support. A panel crop alone cannot
provide it. No full-frame copy or extra decoder has been inserted in
the live acquisition path. Do not claim the replay mapping as a live
zero-copy registration implementation.

## Transport and mathematical boundary

Use the proposed topic `/oasis/station/measurement/optical_v1` with
best effort, volatile history depth two, std_msgs/UInt8MultiArray,
empty layout, zero offset. The 32 KiB application cap is enforced
before publication and before parsing. A future bounded IDL can enforce
it before DDS allocation. This does not reuse legacy `/station/optical/contact`
or its `oasis.station.optical/1` payload.

* Canonical UTF-8 JSON uses sorted keys, compact separators, finite numbers
  and exact integer ns. Schema is `oasis.station.native/1`. Preserve the
  original bytes, packet SHA-256, relay GID, receipt and use clocks.
* The basis pins the original camera writer, compact boot UUID, generation,
  lens, survey, base calibration file, held camera revision, contact
  candidate, stripe, stationary lock, placement, reference fit, lock file
  and registration implementation. Carry the ordered sleeper supports and
  signed factor columns in SI. Archive and synthetic packets cannot enter
  a Station-bound receiver. Only opt-in fixtures accept synthetic input.
* The to endpoint carries all 32 native header words and the detector
  observation, distinct publisher sequence, image identity, original
  receipt clock, expiry and support. Keep body and end masks, both head
  verdicts, signed native rail residuals, missing sites, wall residuals,
  contrast, support order and independent verification. Missing contact
  does not establish clear occupancy. Keep wheel contact, measured edge,
  signed rear and placement allowance distinct.
* Motion is null on withdrawal, an unavailable match or a first anchor.
  Valid pairs repeat the exact from endpoint. Feature arrays are sensor
  x0, y0, x1, y1, LK error and return distance. Reverse arrays are reverse
  error and return x, y. All coordinates and return distances are pixels.
  The displacement follows increasing local contact s in metres. Project
  the median horizontal LK shift through the common side plane at the
  initial panel u. The difference of absolute positions is only a check.
  A signed rear increases in the opposite direction. Velocity is the
  same displacement divided by elapsed sensor seconds.
* Retain the shared pixel, time, lens, pose, rail, support and placement
  keys across consecutive observations. The conditional matrix follows
  one common displacement perturbation and its velocity derivative.
  The one-pixel floor and delete-one sensitivities are diagnostics.
  Absolute covariance remains null. Timing, row bias, plane, survey and
  other unknown effects remain unresolved. Never supply independent
  position, displacement and velocity updates from these values.
* Only independently admitted records go to the 2L.17d mathematical
  consumer. It owns unwrapped route and epoch association, statistical
  propagation and world-model integration. This adapter does not update
  a tracker or return a command.

## Distribution and release

On MegaPegasus keep the H.264 decode and camera info for display and
the independent decoded qualification path. Retain the legacy grid,
mount, rail projection and image-based boxcar observations until a
matched replacement has demonstrated coverage, uncertainty and timely
withdrawal. Audit native_feed.cpp, optical_input.cpp, camera registration
and the HUD by source exposure before retiring duplicate measurement
work. There is no separate Station flow overlay to remove at this
baseline. Local safety never waits for distributed fusion.

Keep the complete series outside cruise-only. The standalone target has
no install rules. Keep optical registration, packager, service and
acceptance changes separate from any later reviewed integration.
