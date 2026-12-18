# Motor 01 commissioning · Station · 18 December 2026

**Staged, disabled.** The live checkout stays at `87c5e03b`. No physical
demand, restart, upload or reset. No new driving time, unsuccessful starts,
recoveries, interventions, laps or parking results. The prior
[simulation target](train-control.md#one-shared-station-reader) is complete.
All synthetic counts below are bench stimuli. The next hardware operation
is a power-isolated output and takeover check.

**Decision.** The 223.946 ms gap included a late control iteration and a
simulated stop. The final 21-minute loaded test delivered 25,186/25,186
frames, maximum decision to PTY 79.818 ms and maximum renewal interval
117.931 ms. Hardware timing is open. The rear stripe end now crosses
+40 mm right of print center. On held-out armed returns the scorer found
12/12 with no false crossings. Historical L67 at inferred 57 measures
41.847526 s there, versus the recorded landmark at 41.866166 s.
No physical speed, including 38 for parking, is qualified on this build.

**Cost before requesting assistance.** About 76 minutes of engineering
from 02:29 PST including overlapping tests. Two failed 21-minute bench
runs are included. Zero operator wait, physical drive, failed launch or
recovery time through this checkpoint.

See the [timing and crossing analysis](train-control.md#decision-and-output-timing) for the measurements.

## What can be observed

| Link | Station evidence and limit |
|---|---|
|Request and calculation|Conductor publishes duty and D4 separately. Driver truncates 1023 × float32(0.020527 × abs(V)). Bin centers for 53/55/57/59/64/68 are 2.548/2.643/2.738/2.833/3.072/3.262 V.|
|Serial and MCU|Trace publication, callback, gate, queued write and bytes at PTY separately. A USB write does not prove parser receipt. The Uno has no applied-duty reply. The December isolated 14,298-byte readback matched the watchdog build. simavr's last rise was 249.8682 ms after frame start. Neither checks today's devices.|
|Applied output|At the [Uno](https://store.arduino.cc/products/arduino-uno-rev3), D4 low commands forward, D5 uses Timer0 OC0B. DTR can reset the board. The [18v15](https://www.pololu.com/product/755) brakes at PWM low. D8/D7 fault flags are insufficient for general overcurrent and thermal protection.|
|Rail|Signed A3/A4 divider difference, polarity reversed at Station, gain 0.9825 and roughly 73.53 ms time constant. Compare polarity, loaded gain and zero independently. A0 read full-scale 18.134 V, consistent with the reported divider fault. Check the supply with a meter. The old 12 V 5 A label is no current limit for Motor 01. A1 is an uncalibrated ACS712 tap.|
|Loading|PCA9548A channels 1/6 multiplex two [ACS37800s](https://www.allegromicro.com/en/products/sense/current-sensor-ics/integrated-current-sensors/acs37800). Use equal-stamp OK pairs, both channels and their own idle bands. These windowed samples cannot resolve peak winding current, joules, position or contact alone.|
|Motion|Only Station's registered 640×480 H.264 plus CameraInfo feeds the tracker. Confirm departure, returns and rest separately. A Logitech 046d:0a03 microphone is present on ALSA card 3. Tone corroborates load at most. Timing and gain are uncalibrated.|

Passive inventory found 119 samples on each feeder, last 113.31/50.48 mA,
status OK, no overcurrent, duty and differential zero, both fault counters
zero and E-stop false. These readings cannot establish physical isolation.
MegaPegasus (`oceanplatform`) had USB DualSense 054c:0ce6 and Kodi as
input publisher. Station saw 138 reports, initial maximum age 224.275 ms.
A loaded repeat reached 298.105 ms with 144 reports, beyond the 250 ms
manual timeout. These are independent subscriber ages. Keep the independent stop accessible.
A loaded subnet probe discovered both meter publishers but received no
pairs in its short window. A concurrent local subscriber still saw pairs.
A repeat obtained 122 readings on each channel, last 118.39/49.75 mA,
with fresh rail zero. The log includes transient sensor coherence errors
followed by recovery. Keep expiry and overcurrent checks in force.
The Station USB survey found no logic recorder or motor thermometer.
A CPU thermal sensor does not measure motor or driver temperature.

## Minimum physical work

| Item | First use, existing evidence and substitute | Duration and blocker |
|---|---|---|
|Traction and both feeders|Prevent motion or backfeed on configuration, reset and loss tests. Independently check supply removal and both disconnected paths at the work site. Neither software zero nor old confirmation suffices.|Blocks hardware output tests. Maintain through isolated work and recheck after wiring or reset-capable maintenance.|
|D4/D5|Verify direction, pulses, true low and loss of drive with a 5 V-safe timed logic recorder or scope at the driver. Capture the UART RX too for exact last-frame-to-cutoff timing, or report bounds. Preserve complete waveforms and short pulses.|Blocks output qualification. The current scorer also needs fresh applied counts in operation. A validated equivalent readback could replace the sampler. No permanent laboratory scope mandate.|
|Current|Confirm feeder identity, bias and scale with a known safe load and suitable reference. Check supply protection independently. Observe running and breakaway load during the bounded start.|No block on isolated pins. Sound limits and valid paired readings for powered tests, both monitored continuously. Separate precision logger optional.|
|Temperature|Unknown motor and driver heating. Check initial and post-shot temperature and cooling with an appropriate surface probe or validated equivalent. Temperature at the case lags winding temperature.|No block on isolated work. Limit energy and observe during first shots. For sustained operation use a validated time/load envelope or direct monitoring and cutoff. No permanent logger implied.|
|Containment|Inspect consist, grade, clearances and falling hazards. Prior Motor 06 incidents included a three-foot fall. Use a physical catch or equivalent contained route.|Before any motion and throughout. Motor 06 incidents supply no Motor 01 speed limit.|
|Stop|Verify the local manual B latch, timeout and independent accessible traction cutoff covering both feeds. Wireless delivery can fail and the latch is process-local.|Test B isolated. An effective independent stop is needed throughout powered work. A software stop alone is insufficient.|
|Off-camera observation|A jam can draw ordinary current. An on-site observer with the stop can verify travel and hidden hazards, or use an existing independent view with adequate coverage.|During powered qualification and while blind hazards remain uncontrolled. Keep this evidence outside the product. No new camera needed.|
|Controller handoff|Exercise real neutral, deliberate claim, release, timeout and B with traction removed. USB presence, passive traffic and synthetic input cover only parts of the chain.|Once per relevant change before powered handoff. Keep manual priority available. An idle pad is no propulsion heartbeat.|
|Mac independence|Loopback-only detached execution, local CLI and owner replacement remove the remote client from the control path.|Software check completed. No physical Mac unplug or permanent Mac condition required.|

## Short commissioning sequence

1. With independently verified isolation, preserve any operator stop.
   Check fresh zero and neutral. Check the idle waveform, configuration,
   D4 direction at zero and short manual drive through the sole owner.
   Once cleared for the isolated test, start neutral, use A with a light
   right trigger, release to neutral and verify zero. Check lost reports,
   deliberate takeover and B separately. Preserve any latched stop.
   Inhibit host renewal during an isolated active window and measure decay
   to continuous low independently. Verify no resumed output until fresh
   zero, neutral and new intentional demand. A commanded zero tests a
   different mechanism. Leave power off on any anomaly. Do not open a
   second serial port. Reopening the bridge can reset the Uno. No upload is needed.
2. Verify the actual supply, current protection and feeder scale. Use a
   bounded known load for rail sign, gain and settling. Check the camera
   fit and motor identity. Establish electrical, thermal, clearance and
   shutdown bounds for one shot before restoring traction by agreement.
   Do not require a measured lap, brake model or thermal curve to take that
   first observation.
3. Choose **one** supported launch within those bounds. Inferred 57 has
   the strongest nearby historical pace evidence (about 2.51 V loaded).
   Allow for observed 3.071 s breakaway only if permitted by the independent
   limits. Measure pin onset, rail rise, paired RMS, time to two advances,
   grade response and thermal change. Stop if unresolved. Loaded stationary
   behavior warrants checking drag or effort. Normal voltage with sustained
   near-idle pairs warrants a contact investigation. A single dip, sound
   or still frame justifies neither a repeat nor a reseat.
4. If the same bounded exposure covers a return, use it. Otherwise extend
   once supported. `check` stops at the first moving return or earlier
   limit. Measure brake-to-rest from output, rail and post-stop images.
   Test a lower `roll` only after established movement. Compare 55 and
   53 first if authorized, then bracket by small steps on the actual grade.
   Keep the lowest repeatable through drive and measured coast scatter.
   Do not assume 38 can move. A failed rolling step ends the check.
5. With qualified settings, stop band and temperature budget, `study`
   takes three matched +40 marks for two consecutive laps per count.
   Run 59, then 64, 68 and further admitted increments toward 20.000 s
   only with headroom. A shorter ladder can qualify 59 before adding 64.
   The controller excludes transitions and broken chains, bounds recovery
   and overdue progress, separates the best setting with a lower pair,
   repeats it independently, descends to 55 and verifies Station rest at
   zero. No separate approval per admitted step. Hold on exhausted limits,
   manual takeover, alarms or unverified parking. Review total exposure
   and cooling across dispatches. A new process cannot restore permission.

## Station release and rollback

The mode-0700 directory is private to the Station management account.
The [stager](../oasis_control/scripts/stage-motor01.sh) builds `oasis_control` and `oasis_drivers_py`
against the existing Lyrical install. The prepared prefix contains private
PyAV and the four matched camera files. The launch description resolves to
conductor and WoL in both environments. The bridge instance launches
Telemetrix alone. The optional override selects the bridge startup change
only on the bridge instance. No boot enablement, camera, telemetry, input
host or perception change. One D4/D5 publisher and one
bridge subscriber were observed. No installed traction worker, campaign
service or active old overlay was found. Historical archives are inert.
ROS graph counts detect extra endpoints, but cannot authenticate an
impersonating publisher. Keep the trusted graph and sole Uno owner under
observation. Stop on any unexpected participant.

Offline systemd verification passed on copies of both units with and
without the overrides. Fresh shells resolved both package prefixes, launch
targets and calibration files. The two source trees matched the staged
copies, as did the installed Python modules. The SHA-256 digests of the
sorted file checksum lists start with `8cd1d3243421` for control and
`7b84024ab3ca` for drivers. The Mac passed 385 control tests,
192 driver tests, formatting, imports, lint and typing. The Linux-only
serial ownership test passed on Station. At 03:43 PST the four original
unit PIDs were unchanged, bridge PID 1928829 alone held ttyACM0, duty
and traction voltage read zero, both feeders updated, E-stop was false
and neither override was installed. Bridge and control stayed boot-disabled.

The installed-conductor trial used a private loopback network and IPC,
two concurrent compilers, ROS services simulating device setup, a
re-stamped Station keyframe, feedback generated from PTY reception and
synthetic pad messages. No network path to the Mac existed. Earlier
attempts exposed a clearance race, stale samples and pin blocks finishing
during observation. They stayed at zero or stopped. Timestamp the decision
after command receipt, carry a new capture into the next decision with
its original timestamp and retain three outstanding feeder stamps to
match interleaved callbacks.

Both modes, local stop, deliberate manual claim, lost pin data, forced
owner loss, idle replacement, B latch and refused restart passed twice.
All 710 PWM frames matched before the import change (`full6`), then
869/869 in `full7`, including 25 at 57 and 20 at 59. Maximum timer work
through dispatch was 23.962 ms. Active publication to PTY had median
15.397 ms, p95 36.603, p99 and max 41.906. The largest adjacent active
receipt gap was 92.972 ms. The intentional SIGKILL produced an 8.541 s
gap to the next zero. The test fixture expired and a new dispatch was
required. The real watchdog remains unverified. The shell stop took
0.900 s under load. Do not rely on it as the emergency cutoff.
Only the installed timer trial used the full conductor entry point.
The long bench clocks the same writer directly and bypasses board
discovery, boot, restoration and physical sensing.

Use these shell variables in the Station management shell. Agent invocations
also go through `~/.local/bin/oasis-agent-run --emoji 🚉 --label Motor01`
outside sudo. Files in `stage/iso*` and `stage/full*` contain synthetic
test inputs. Never copy them into the run directory.

```sh
base="$HOME/.local/state/oasis/motor01-commission/stage"
release="$base/v4"
run="$HOME/.local/state/oasis/motor01"
drop=/etc/systemd/system/oasis_control.service.d/90-motor01.conf
bridge=/etc/systemd/system/oasis_drivers@bridge.service.d/90-motor01-bridge.conf
```

The prepared prefix already exists. To rebuild into a **new** directory
from both verified package copies in `stage/src`, run the following.

```sh
"$base/src/oasis_control/scripts/stage-motor01.sh" "$base/new" \
  "$release/cal" "$release/av"
```

**Inactive procedure.** Combine the new bridge startup with the
isolated watchdog and restoration test. This is a reset-capable operation.
Require explicit permission, physically verified isolation, rest, neutral
pad, unlatched stop, fresh ADC and commanded zero, correct split units and
sole by-id owner. Preserve the current boot policy. Stop on any failure.

```sh
test ! -e "$run/cal" && cp -R "$release/cal" "$run/cal"
diff -qr "$release/cal" "$run/cal" &&
  test ! -e "$drop" && test ! -e "$bridge" &&
  sudo -n systemctl stop oasis_control.service &&
  sudo -n systemctl stop oasis_drivers@bridge.service
sudo -n fuser -v /dev/ttyACM0
```

Check actual release and the same Uno identity before proceeding. Leave
both feeds isolated. Keep the capture running through serial open.

```sh
sudo -n install -Dm 0644 "$release/90-motor01-bridge.conf" "$bridge" &&
  sudo -n install -m 0644 "$release/90-motor01.conf" "$drop" &&
  sudo -n systemctl daemon-reload &&
  sudo -n systemctl start oasis_drivers@bridge.service
sudo -n fuser -v /dev/ttyACM0
```

Confirm the replacement bridge alone holds the tty, restored D5 low,
a completed replay and fresh ADC reports before
`sudo -n systemctl start oasis_control.service`. Verify the staged
conductor, single writer, fresh voltage and duty zero, feeder stamps,
camera alignment, pin recording and E-stop state. For a later change
limited to control, restart only `oasis_control.service` at verified zero.
Do not reopen the port to inspect it.

The following are separate local commands.
`--clear` is a new one-run authorization after the physical checks. No
power profile is provisioned. A failed reply never implies stopped output.

```sh
"$release/motor01" status
"$release/motor01" check --profile "$run/check.json" --clear
"$release/motor01" study --profile "$run/study.json" --clear
"$release/motor01" stop
"$release/motor01" status
```

`stop` requests study zero. Verify actual pins and rail separately. It leaves
manual authority and B intact. A neutral pad already in control remains
owner while its reports renew. Confirm release before local dispatch.
Commissioning disables the legacy park, hold and kid-mode toggles. To roll back
under the same isolated, unlatched, fresh-zero conditions, remove only the
matching overrides. Verify the port release again before starting the
bridge. Confirm the original prefix, sole owner, low output and fresh
feedback before starting control. Repeat the writer and zero checks.

```sh
cmp "$release/90-motor01.conf" "$drop" &&
  cmp "$release/90-motor01-bridge.conf" "$bridge" &&
  sudo -n systemctl stop oasis_control.service &&
  sudo -n systemctl stop oasis_drivers@bridge.service &&
  sudo -n rm -- "$drop" "$bridge" &&
  sudo -n systemctl daemon-reload
sudo -n fuser -v /dev/ttyACM0
# After verifying release
sudo -n systemctl start oasis_drivers@bridge.service
# After verifying bridge restoration
sudo -n systemctl start oasis_control.service
```

## Measurement inputs

- [Configuration](../oasis_control/oasis_control/train/commission.py) uses
  JSON `motor` equal to `"01"`, `mode` equal to `"check"` or `"study"`,
  `seconds`, `max_a2_s`, `max_amps`, `suspect_a`, `max_volts`, `start`,
  `breakaway` and `exposure` in seconds, and `counts`. Check admits just
  the launch plus optional lower `roll`. Accumulate the larger feeder RMS
  squared over time, using the cap for missing data. Reserve 0.50 s for a
  tick, two dispatch windows and watchdog. Bound additional USB and
  shutdown delay physically. This proxy cannot certify winding temperature.
- Study adds `loaded`, `speeds` in mm/s by count, `acceleration` in seconds,
  fractional `drift`, `retry_budget` in normalized duty² seconds, `ladder`
  rows [count, fastest s, slowest s, peak A] starting 55,59, and `parking`
  with `approach`, `crawl`, `brake` and `coast_spread` in seconds,
  `return_drive` permission, `goal` and `tolerance` in mm, `verify` and
  `approach_budget` in seconds. Use measured settings and current limits.
- [Receiver](../oasis_control/oasis_control/nodes/motor01.py) at
  `$run/pins.sock` expects local Unix datagrams. Eight little-endian bytes
  give Station monotonic capture-end nanoseconds, followed by 32,000
  contiguous bytes at 4 MS/s, bit 0 D4, bit 1 D5, others zero. Supply
  20 windows/s with clock alignment and gap reporting. Six complete stable
  cycles, period 4096 ±48 samples and 256 × high/period − 1 within 0.25
  of the same bin, or continuous low. Mixed windows, stale data or wrong
  direction fail closed. These 8 ms samples cannot exclude pulses between
  windows. Keep the uninterrupted qualification capture separately.
  **No physical sampler or device-specific adapter has been verified.**
  Never inject requests, inferred voltage or test samples as feedback.
- Station retains `run-*.jsonl` with settings, plane, decisions, observations,
  exclusions, crossings and stop evidence. Reject incomplete traces.
  The Mac and Station retain `~/.local/state/oasis/motor01-commission`.
  See `geometry.py`, `compare.py`, `steady.py` and `geometry/` on the Mac,
  `sustained/`, `group/loaded/`, `flat/sustained/`, `guard/sustained/` and `stage/` on Station. Earlier results
  remain in `train-progress` and the original Train dataset.
