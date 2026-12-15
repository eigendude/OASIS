# Station motor acoustics

The optional recorder runs on Station. It follows the existing experiment
recorder from its approved event through the end of the recording, including
post-roll. It never opens PCM during standby. A supervisor, passive
`train start`, shadow watch, camera warm-up or offline replay cannot start it.
There is no always-on microphone service. Only authorize experiments where
recording the surrounding room is permitted.

## Station setup

Use the updated `oasis_control` client and generated `oasis_msgs` in the
experiment environment. Keep the pinned client of an ongoing study intact.
Include the acoustics directory and microphone node in any new client
snapshot. Check imports in that snapshot before admitting experiments.
Include the drivers package's audio codec and libFLAC for live listeners.
A missing MicrophoneFlac interface disables ROS audio publication.
The worker can still save PCM. The conductor and MCU bridge do not need
changes or restarts. Audio never enters their executors, lease decisions,
watchdogs, mandatory recorder queue, required topic lists or sample counts.

The Guitar Hero RedOctane E-UR20 on Station identifies as Logitech USB
Microphone, USB 046d:0a03. Inspect `lsusb -d 046d:0a03`, the matching
`/proc/asound/card*/usbid`, `stream0` and `usbmixer` without starting a
recording. This unit lists S16_LE mono at 8000, 11025, 22050, 44100 and
48000 Hz. The recorder selects the direct ALSA hw interface at 48000 Hz,
with software rate conversion disabled. It checks negotiated hardware
parameters and requires exactly the physical volume and mute controls.
It verifies the initial hardware volume step of 8 and checks again each
second. It never unmutes the microphone or changes its level. No software
AGC, voice enhancement or noise suppression is applied.

Station uses this account-specific rule in
`/etc/udev/rules.d/99-oasis-train-microphone.rules`. It requires setfacl.

```udev
ACTION=="add|change", SUBSYSTEM=="sound", KERNEL=="pcmC*D0c|controlC*", ATTRS{idVendor}=="046d", ATTRS{idProduct}=="0a03", RUN+="/usr/bin/setfacl -m u:ubuntu:rw $env{DEVNAME}"
```

To undo the grant, remove that rule, reload rules with
`sudo udevadm control --reload-rules` and remove the ubuntu ACL with
`sudo setfacl -x u:ubuntu` on the matched capture and control nodes.
Recheck the card number against usbid first. Avoid a fleet-wide udev trigger.

## Archive and timing

Audio belongs to the local recorder account. On Ubuntu the root is
`~/Documents/audio`. On an ABN such as `abn-007000`, use the persistent
`/data/aclima/audio` directory. This storage convention does not start
environmental monitoring or transfer recordings between hosts.

After approval the Station worker writes to
`<audio root>/<session ID>/microphone/`. At close, it includes those files
in the experiment's `microphone/` directory as hard links on the same
filesystem or copies across filesystems. Treat both views as immutable.
Copying the complete session still works without the audio volume.
If export is interrupted, recover the originals from the audio root.

Retain the entire session, including its private `microphone/` directory.
The recorder opens hardware in a lower-priority child, writes locally and
hands blocks to a bounded, nonblocking queue. Only matched listeners on
`/oasis/station/microphone/flac` trigger encoding. Each volatile best-effort
`oasis_msgs/msg/MicrophoneFlac` packet is an independent lossless stream
of up to 960 mono samples. Bar uses the same format on
`/oasis/bar/microphone` with its own independent capture lifecycle.
Closing the Station parent's pipe ends Station capture.
Check `microphone-error.json` and the audio metadata for failures. An
unplug, overrun, gain change or free space below 2 GiB ends audio only.

- `audio.pcm` contains the exact mono S16_LE stream. Each frame is two
  bytes, starting at offset twice the zero-based frame number.
- `audio.jsonl` indexes each block by first frame, count, estimated Unix
  nanoseconds of the first frame and the ALSA query duration in ns.
  The midpoint of the driver query minus the duration of the frames read
  and the remaining capture delay estimates the sample time. USB transport
  latency and hardware clock error limit accuracy. These are estimates,
  with no hardware exposure trigger shared by the camera and microphone.
- `audio.json` records the negotiated mode, gain, counts, CPU seconds,
  elapsed seconds, archive bytes and counter snapshots. USB urbnum counts
  requests. Network counters cover the whole host. Published payload
  bytes alone cannot establish network traffic or the number of listeners.

Allow 96,000 bytes/s for the original PCM plus the index. Preserve the
camera files, manifest, native telemetry and controller events. Record the
distance from motors to mic surface and how the microphone is supported.
The single Dec 14 idle reference was 10 cm with the mic resting on the
table. Vibration through the table may contribute to that spectrum. Keep
placement, gain, motor labels, load and direction consistent for comparison.
Record a new traction-off reference under authorization after setup changes.

## Offline review

After copying the session, derive its native `samples.jsonl` as usual.
The analyzer accepts a separate export with `--samples PATH`. In the
OASIS Python environment on a workstation, run the following from source.

```bash
export PYTHONPATH="$PWD/oasis_perception_py:$PYTHONPATH"
python3 -m oasis_perception.cli.train_acoustics "$idle" "$idle_review"
python3 -m oasis_perception.cli.train_acoustics "$session" "$review" \
    --baseline "$idle_review/off.npy"
```

Open index.html beside its WAV. Select a frequency range and click either
plot to seek. The display uses 62.5 Hz bands. The listening copy follows
median clock offsets for each second, interpolates drift, leaves gaps
silent and rejects backwards jumps. The FFT always uses the native PCM.

The [experiment renderer](train-camera.md) produces a 1920 × 1080 review.
Use a `session` column in chapters.csv for explicit paths relative to the
report or absolute paths. Otherwise it checks the matching camera and
report subdirectories, sessions/source, the report directory itself and
source/data/sessions. It skips ambiguous matches. It aligns by
`local_zero_ns` and exclusive `end_frame` at 15 fps. Chapters without
audio remain silent. The renderer adds AAC, an adjacent .acoustics.html
review and a .acoustics directory of per-chapter measurements when
archives are available. `--baseline` accepts the same optional off.npy.

For the continuous lap study export, use its timeline.json, run JSON
files and retained run/data/sessions directories. The following creates
a new MP4 without re-encoding the pictures. With `--template`, keep the
new MP4 next to the existing report and assets. The original remains intact.

```bash
python3 -m oasis_perception.cli.train_acoustics "$study" "$out/review.mp4" \
    --video "$out/silent.mp4" --template "$out/index.html" \
    --baseline "$idle_review/off.npy"
```

## Interpretation

Each 6144-sample Hann window covers 128 ms or 125 nominal PWM cycles.
The hop is 32 ms and bins are 7.8125 Hz apart. Keep spectra.npz for
full-resolution spectra, frequency bins and window centers. Features
include RMS, clipping, strongest tone above 40 Hz, the fundamental and
five harmonics, a peak excluding the PWM bands and 4–16 kHz energy.
The 976.5625 Hz switching frequency does not establish RPM.

features.csv retains the source times used for each measurement. Use
header time when available, then DDS source and callback time. Nearest
matches expire after 100 ms. Speed uses two bracketing exposures of the
same panel coordinate at most 100 ms apart. Missing positions remain
unknown. controller.csv locates digital changes by native sample index.
Review the full controller records for analog axes.

The off label requires zero duty and less than 0.1 V measured, excluding
observed motion above the 10 mm/s analysis threshold. Verify rest and
exclude coasting before accepting a baseline. Use measured current and
camera evidence to distinguish powered low speed from motion. A drop
candidate marks both feeder magnitudes falling by more than half with
unchanged nonzero duty. Inspect the native readings for contact loss.

fingerprint.csv summarizes median spectra by observed state. Compare
matched runs by motor ID. correlations.csv gives descriptive Pearson
coefficients against voltage magnitude, each feeder magnitude and speed.
Neighboring windows overlap. Check persistent peaks across repeated
speeds and loads before attributing resonance, gear or bearing noise,
rotation rate, contact faults or degradation to a particular motor.

## Shadow review of a powered session

Use the closed archive, including the exported samples.jsonl, experiment
events and microphone directory. Use a separate idle review from the
same microphone, hardware gain and position. Supply the Station camera
directory with timestamped JPEGs, intrinsics and recorded detections.

```bash
python3 -m oasis_perception.cli.powered_acoustics \
    "$session" "$idle_review" "$new_output" --camera "$camera"
```

Omit --camera for an audio-only report. The review never opens a device,
publishes messages or writes into the session. The player follows the
audio clock and holds Station exposures at 15 fps in a 1080p MP4. Only
the listening WAV and AAC derivative use a constant gain of up to 30 dB,
with 3 dB headroom. Retain the original PCM, sample index and gain metadata.

Use shadow.csv for aligned observations. Spectra use the native samples.
For each of six PWM orders, compare the maximum in the center bin and
its two neighbors with the idle distribution of that maximum. Paired
local maxima 31.25 to 250 Hz either side of a carrier are sideband
candidates when both peaks and the carrier exceed their idle 95th
percentiles by 6 dB. peaks.csv, when present, follows up to three other
local peaks within three bins per hop. Tracks can switch near crossings.
The idle distribution describes one room recording. Fans and table
vibration can change after that recording.

Use the camera sequence to select one panel edge at a time. A local
line fit needs at least three bracketing exposures within 150 ms on
either side, gaps at most 100 ms and residuals at most 3 mm. Breakaway
requires 3 mm travel and 10 mm/s speed. Rolling and loaded low-motion
labels require at least 250 ms of history. Acceleration uses changes
above 30 mm/s². Pass-by follows the experiment sequence. Check the video
for occlusion, wheel rotation and changing distance.

Compare both feeder currents with at least five distinct paired scans
during traction off. Each tolerance is the larger of 10 mA and three
robust standard deviations estimated from median absolute deviation.
A return to idle-like readings during drive above 0.5 V is a candidate
interruption only if the load previously differed. Continued load without
car travel cannot by itself separate binding, limited torque and slip.
Review consecutive scans, stop events and post-stop footage independently.

phase-fingerprint.csv contains per-phase median spectra excluding clipped
windows. phases.csv names the recorded motor or combination. velocity.csv
uses nonoverlapping windows and removes the linear effect of voltage
magnitude from both variables, optionally also adjusting for panel position.
It requires at least eight usable observations, 10 mm/s velocity range
and 2 mm/s residual standard deviation. These are exploratory associations
across many features. Validate across separate runs, matched loads,
motors and positions before drawing mechanical conclusions.

overhead.json reports recorder process CPU including publication during
capture, USB request counts, storage and submitted PCM payload. Interface
byte deltas include all host traffic. They cannot isolate DDS wire cost
or establish receiver delivery. Missing audio or a failed review has
no bearing on experiment admission, status, recovery or termination.

## Room study and matched controls

Run the room study after powered_acoustics, with the directory holding
the archived idle-baseline and idle-review, the reports root and one or
more closed session directories. Each session's existing review must
live in its own subdirectory named by the session ID.

```bash
python3 -m oasis_perception.cli.room_study "$state" "$reports" "$session1" "$session2"
```

Open room.html with its sibling files in place. A star selects the largest
whine increase among witnessed returns in that run. A camera approach
without a return stays available separately. Select the loaded interval
to compare the loudness before resolved travel at the highest median
measured voltage with a parked interval. The full attempt includes pre-roll
and stopping. Relative playback gain is shared across the comparison.
The loudness units are uncalibrated. Keep the original PCM for analysis.

The detector uses six disjoint 128 ms windows per event. Integrate the
three bins around nominal PWM with the Hann energy correction. A detection
requires four windows at least 6 dB above the calibration 95th percentile.
Estimate the threshold from the first four seconds of the independent idle
recording. Test the same detector on held-out quiet intervals and parked
intervals in each run. The historical 5.729 s idle peak stays unattributed.
A sustained detection measures acoustic energy and cannot establish travel.

The optional context/<session-id>.jsonl journal retains timestamped fan,
speaker, Spotify and packet receipt observations. Match past observations
only, expiring Spotify after five seconds and other readings after two.
Generic device names are preserved. Spotify app volume is separate from
speaker volume. Only classify possible masking when matched music, route
and volume are observed throughout both comparison intervals. No historical
context is inferred from live readings. Compare motors at the same camera
landmark within 10 mm and 10 percent signed velocity. Neither equal panel
position nor a matched interval guarantees equal vibration or room noise.
