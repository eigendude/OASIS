# Station restart safety

**Ordinary connected operation uses best-effort software protection.**
Run authorized experiments on a clear, contained path with the single
conductor, Telemetrix and Uno kept running. After verifying rest, zero
feedback and revocation, replace only the [campaign clients](train-campaign.md).
Check a fresh idle epoch and the actual live streams before each grant.
A genuine E-stop stays latched until the operator clears it. B cannot
reach the control process while it is down.

**Reset and bootloader output remain unverified.** Unintended motor pulses
are possible on reset, bootloader entry and upload. The new firmware
cannot enforce inhibition before it runs. Zero requests, a filtered
voltage near zero and a watchdog test cannot rule out short pulses.
No independent electrical cutoff or pulse recorder is installed.
The Uno was flashed under isolation on 13 December 2026. Defer firmware
work and disruptive restarts during experiments. The historical
[interlock proposal](train-connected-maintenance.md) and commissioning
notes below are deferred and do not gate ordinary operation.

## Host-only reload at verified zero

On December 16 the operator authorized a conductor-only reload with the
supply energized. The site has no traction switch. This exception applies
to the host process only. There is residual risk of unintended output and
B is unavailable while the conductor is down. Never infer isolation from
these checks or extend this permission to Telemetrix, firmware or resets.

For that scope serialize on the maintenance and study locks. Require
no pending grants, hold the private grant directory read-only and keep
the serial bridge running. Verify rest and five seconds of fresh zero
request, duty and feedback, no owner, no lease, no fault and no latch.
Preserve configuration and the old epoch. Restart only oasis_control.service.
Check the new process and source, unchanged bridge PID and fresh idle epoch
using the same zero checks. Keep grants blocked on failure. Verify pinned
client versions before releasing the grant hold. Never carry a command
or grant across a restart. Reacquire the actual pose under a new grant.

## Independent isolation for other restarts

The December 16 inventory found no remotely operable traction switch with
independent isolation feedback and no verified external bridge inhibit.
The three Hue plugs serve other loads. The Train UPS switches its entire
load. Neither the saturated supply ADC nor a quiet PWM reading proves
isolation. Leave the conductor up when these capabilities are missing.

For a future automatic restart, first verify rest, released ownership,
no pending grant and fresh zero request, duty and feedback. Record the
original power state and E-stop. Acquire an exclusive maintenance hold.
Before stopping the conductor require independent continuous proof that
the traction source is isolated or the motor bridge is hardware inhibited.
Keep the bridge service and Uno running. Validate the new single conductor,
new epoch, idle output, latch persistence, pad outage, delivered B, takeover
and lease expiry under isolation. Exercise deliberate fault inputs in the
isolated test instance. Never clear a real latch. Abort restoration on
lost proof, ambiguity, operator action or a failed check. Only undo a
power-off made by this transaction with unchanged operator intent.
Verify fresh idle again before a separate pose check and new grant.

## What requires a stop

| Operation | Current behavior | Required boundary |
| --- | --- | --- |
| Prepare, analyze, replace idle campaign clients | One conductor stays up. No local grant means no autonomous authority. | No service restart or feeder change. Check the previous session ended. |
| Replace a live driver or supervisor | Missing renewal expires. A new writer cannot inherit its predecessor's lease. | Stop, verify rest and revoke before any new grant. Never recover automatically from E-stop. |
| Restart, crash or update conductor | Shutdown requests zero for manual and autonomous owners when ROS is available. A crash can leave the last PWM active. | Use the explicit host-only exception above when authorized. Otherwise defer without isolation or an independent inhibit. |
| Stop or replace Telemetrix, reconnect USB, restore cache | Best effort zero on orderly stop. D5 is restored at zero before other outputs. Live duty is never queued for replay. A fresh post-restore zero is required. | Defer until isolated. A serial open can reset the Uno. |
| Reset, bootload, flash or power-cycle the Uno, reboot Station | The MCU may reset or stay powered across host loss. Neither path proves output off. | Defer until isolated. Keep driver power and both feeders isolated throughout. |
| Work on track, wiring, power, motor, interlock or measurement gear | Software cannot exclude backfeed, a shorted output or welded contacts. | Physical isolation and independent verification regardless of routine software qualification. |

## Control path

MegaPegasus reports enter StationInput. Manual modes keep their mappings,
owner arbitration, neutral interlock and 250 ms watchdog. The fresh input
boundary is set after zero PWM and explicit forward initialization. Camera
cruise also rejects pre-initialization publications. B still toggles the
software latch. A newly seen held B cannot release a stop. A supervisor
can only engage it. Neutral is required after release.

The Telemetrix conductor locks a private file in
`~/.local/state/oasis/traction/` before opening ROS endpoints. It consumes
and syncs the clean record before running. While the conductor is live the
record is empty, so a crash or a loss of power starts inhibited. Unknown,
truncated and missing state also starts latched. Unsafe permissions, a
second holder and I/O errors block startup. Only an orderly idle shutdown
without E-stop, a driver fault, session or permit writes the clean record.
The record proves neither electrical isolation nor delivery of shutdown
zero. Do not delete, seed, copy back or roll back latch state. The previous
conductor and the separate Firmata program do not provide this protection.

Autonomous driver, heartbeat and independent permit deadlines remain
bounded by 250 ms. Camera initialization, motor studies and approval
remain outside StationInput. The conductor is the sole application
writer. ROS graph identity checks assume a trusted graph. They do not
authenticate publishers against a malicious process.

D4 is direction and D5 is PWM. D8/D7 are fault inputs. Startup publishes
zero before forward. Direction and PWM are separate DDS topics. Arrival
order, serial delivery and actual pin order must be checked separately.
The bridge sends idle zeros to the MCU as the conductor refreshes them.
D5 nonzero service requests and alternate digital, servo, fan and effect
writers are excluded. The motor window checks the nested Fast DDS GID,
100 ms DDS age, increasing publication times and a gap under 250 ms.
A replayed cached zero cannot authorize subsequent nonzero commands.
The same fresh writer must first supply zero. A rejected or expired
stream must return through zero.

The Uno starts inhibited. A complete, timely zero PWM frame is needed
after initialization, reset-data, watchdog expiry and invalid motor writes.
A direction change during commanded duty drops D5 and inhibits before
changing D4. Raw digital HIGH on D5 never means full duty. The Timer0
compare interrupt can cut duty while a frame is incomplete. Its 250 ms
clock starts when the parser consumes the first byte. Serial buffering,
clock failure, disabled interrupts, processor faults and a reset before
setup remain outside that protection. Do not add the independent lease,
transport and MCU timeout figures and call them a measured stop time.

The [Uno R3](https://store.arduino.cc/products/arduino-uno-rev3) runs at
16 MHz. [Arduino's serial reset mechanism](https://docs.arduino.cc/arduino-cli/platform-specification)
can trigger a reset on port open. The [ATmega328P data sheet, §13.2](https://ww1.microchip.com/downloads/en/DeviceDoc/Atmel-7810-Automotive-Microcontrollers-ATmega328P_Datasheet.pdf#page=59)
describes high-impedance I/O on reset. The code identifies the driver as
[Pololu 18v15](https://www.pololu.com/product/755). Check the physical
board revision before wiring. Its PWM defaults low, DIR floats and RESET
is pulled high. Pulling RESET low also clears driver fault flags. Keep a
separate sticky record of those faults. The default state does not
protect against an actively driven pulse, a supply fault or a failed FET.

## Isolated Uno deployment

Use Station's management account, the train marker, the active ROS
environment and a reviewed source snapshot. The firmware source must have
the bootstrapped Arduino IDE, libraries and CMake toolchain. Install
libsimavr headers and runtime or extract the Ubuntu packages under
`~/.local/state/oasis/train-restart/sim`. No upload occurs during build.

```bash
tool="$HOME/Documents/oasis/oasis_mcu/scripts/conductor-maintenance.sh"
src="$HOME/Documents/oasis/oasis_mcu"
build="$HOME/.local/state/oasis/train-restart/uno-reviewed"
~/.local/bin/oasis-agent-run --emoji 🚉 --label 'Build conductor' \
  bash "$tool" build "$src" "$build"
```

Check the commit and reviewed HEX hash independently. Use
`flash-isolated MCU_SOURCE BUILD EXPECTED_SHA256` with the same wrapper
**only on the physically isolated fixture**. This mode is an operator
assertion, never an isolation sensor. There is no connected mode. It
requires the known serial number, an idle single writer and active services.
Station's current `cbut` alias uses the ROS distribution workspace under
`ros-ws/oasis-${ROS2_DISTRO}/build/oasis_mcu`. This tool uses a private
build path so that an old HEX cannot be selected by workspace accident.
The target remains `cmake --build . --target upload -- TARGET=telemetrix_node SERIAL_PORT=/dev/ttyACM0`
with verification enabled. Never run the broad `sso` stop alias here.

The script runs the upload image in simavr, resolves only the verified
bridge owner, stops control then drivers, and backs up the complete flash.
An unknown serial holder aborts the operation. It verifies the image with
AVRDUDE, reads back flash and compares the bootloader. After an ambiguous
programming failure, maintain isolation and investigate the device before
restoring the services. Earlier errors request restoration. Following a
verified upload, drivers start first, then an independent listener and
control. A failed listener or missing telemetry blocks release. Check the
actual bridge subprocess, firmware handshake, conductor singleton, latch,
status, feedback, MCU sampling and services. A running launcher is
insufficient. Backups, full logs and observer stamps stay under
`~/.local/state/oasis/train-restart/operation-*`.

The companion `isolated-restarts.sh` needs the same environment and an
already latched passive Station. `isolated-services` tests orderly restart,
loss of the sole conductor process, recovery and a real drivers restart.
`isolated-reboot` records boot ID and requests reboot. After rediscovery,
`after-reboot` checks for an actual change, fresh feedback, serial
ownership, zero and the retained stop. Keep isolation throughout. None
of these commands clears the stop or issues a test throttle.

## Deferred proposal for independent electrical isolation

Build one commissioning fixture with the physical track disconnected.
Use a current-limited, fused supply and a representative dummy load. Verify
the schematic, DC interrupt rating, stored energy, inductive transients,
fault currents, thermal limits, RESET voltage, USB supply and possible
backfeed with the actual installation before selecting components.

1. Provide two independent ways to remove drive. Gate PWM with a
   hardware AND and a defined low output on reset, undervoltage and cable
   removal. Bias DIR to a known state. Add normally open DC-rated power
   isolation with monitored auxiliary contacts and separate isolation of
   both feeder paths. Interrupt both conductors where required to exclude
   alternate returns. Sense each downstream pair differentially. A single
   failed switch must leave another way to remove energy.
2. Use a separately supplied controller and a windowed hardware watchdog
   with its own oscillator. The [TPS3430](https://www.ti.com/product/TPS3430)
   illustrates a watchdog function only. A trip must set a dominant,
   persistent inhibit. A recovered heartbeat cannot re-enable drive.
   Require independent fresh conductor and supervisor challenges for
   autonomous operation. Gate manual operation on the live manual owner.
   Static GPIO, unvalidated serial activity and free-running PWM cannot
   count as renewals. Wire a local hard stop independent of the ROS path.
3. Make maintenance an explicit request with a unique generation. Revoke
   all permits, request zero and withdraw hardware enable. The independent
   circuit inhibits PWM, drops power, opens contacts and acknowledges the
   same generation only after both open indications, downstream voltage
   checks, PWM silence and sensor self-tests agree. Keep maintenance
   latched across host reset, USB cycling, programming and power recovery.
   Missing, stale or contradictory evidence leaves the system inhibited.
4. Before any later enable, require a new boot challenge, healthy power,
   current and stop inputs, no pending fault, verified zero PWM and known
   direction, fresh neutral reports and new authorization. Verify contact
   transitions before allowing PWM. A stuck contact, missing heartbeat,
   unexpected output or E-stop must independently drop and latch drive.
   Software has no latch-clear operation. A routine maintenance release
   must never acknowledge an emergency stop.

## Deferred pulse qualification

Use an independent, isolated differential scope and synchronized logic
acquisition on D4, raw D5, gated PWM, RESET, fault lines, driver OUTA to
OUTB, both downstream feeder pairs, contact feedback and the inhibit latch.
Do not ground a bridge output through a scope. Validate common mode,
thresholds for either polarity, bandwidth and minimum detectable pulse
with injected reference pulses, before and after each case. Start with
at least 10 MS/s per channel and independent sticky asynchronous pulse
catchers through long boots. The sample spacing is 100 ns. Record the
actual verified detection floor. No finite sampling rate proves the
absence of arbitrarily short glitches.

The connected-maintenance screen has 26 cases at four initial conditions.
The earlier 48-case report remains a historical inventory. Its exports
lack a measured trip interval and cannot pass the current screen.

### Independent recorder export

Use a separate recording directory for each repetition, hardware revision
and environmental condition. Exercise the two feeder outputs on contained
dummy loads with the real track physically isolated for commissioning.
Keep the sensors in the circuit. Do not simulate active failure by driving
the train. Repeat at different PWM phases, brownout profiles, cold and warm
starts and adverse service orderings. Test welded contact simulation,
sensor open and short, driver faults, incomplete serial frames, delayed
commands and held controls separately. A failed negative control blocks
qualification even if the matrix is green.

Keep one immutable native instrument archive per case as
`OPERATION-STATE.bin`. Include calibration, trip markers, complete analog
waveforms, operation log, instrument settings and revisions. Beside it
write the matching `.csv` with three header lines. Replace uppercase
placeholders with the actual values. The four identities are lowercase
SHA-256 digests of the as-built manifest, initial software manifest,
restored software manifest and native archive respectively.

```text
rate_hz,10000000
case,OPERATION,STATE,ASSEMBLY,BEFORE,AFTER,NATIVE
start,count,phase,raw_pwm,dir,gated_pwm,driver,near,far,open_a,open_b,glitch,healthy,estop,inhibit,event
```

Use the actual simultaneous sample rate. Each row is a run of identical
samples. Start at zero, count samples and leave no holes. All channel
fields are binary. Normalize DIR to 1 for reverse. Record the raw direction
polarity too. `driver`, `near` and `far` indicate differential magnitudes
over the qualified threshold in either polarity. `open_a` and `open_b`
are the two independent contactor readbacks. `glitch` is the sticky alarm
for out-of-window pulses. `healthy` requires working acquisition and probes
without losses. `estop` includes the persistent stop. `inhibit` is the
hardware block, independent of the software command. Capture the event
window on a separate hardware channel. Do not infer it from silence.

| Phase | Evidence required |
| --- | --- |
| calibrate | Inject low and high into all six signal monitors together. Keep both contacts open. Independently verify both polarities, channel separation and pulse width. |
| pre | At least 1 s of the stated initial condition. For forward and reverse, show the requested direction and simultaneous gate, driver and both loaded outputs spanning at least 0.5 s, with the last active sample within 10 ms of the trigger. |
| trip | Assert event at the maintenance hold request or the actual injected failure. End at verified inhibition. Measure the full delay including detection, gating, contact opening and decay. |
| isolated | For planned work only, at least 1 s of continuous inhibition before the operation. |
| test | For planned work only, reassert event for the entire operation including restoration, at least 1 s. For short operations, bracket with the fixture window. An interrupted upload must stay blocked. |
| post | At least 2 s held quiet through recovery and attempts to replay old commands. For fault cases extend this phase to cover the entire outage and restoration. |
| idle | At least 1 s with both contacts still open and no output. For clean work observe the release to disarmed idle. Faults, interrupted programming and E-stop retain inhibition. |
| check | Repeat monitor injections with contacts open. Retain the stop latch throughout. |

For unexpected failures, trigger the fault directly from the starting
state. Never first issue a maintenance inhibit. Skip `isolated` and `test`.
Keep independent acquisition alive through boot, controller failure and
mains loss. Mark the event channel high only in `trip` and `test`.

```bash
python3 oasis_control/oasis_control/traction/qualification.py "$capture" > matrix.csv
```

The checker returns nonzero on missing or rejected evidence. It checks
file hashes, names, assembly consistency, unique archives and the spans.
`trip_us` measures the recorded event window. The provisional 250 ms
screening ceiling is an outer rejection criterion derived from the existing
control deadline. It does not establish permissible mechanical travel or
safe driver timing. Define shorter channel limits where required and review
native transition waveforms, polarities, rebound, channel skew and energy
against them. Check the stimulus, sensor calibration, repetitions and version
chain independently. Hashes cannot authenticate the recorder or prove an
export faithfully reflects the waveform. A screen result never grants access.
