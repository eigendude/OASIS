# Station restart safety

**Connected maintenance is unqualified.** On 13 December 2026 the Uno was
flashed with traction power isolated and both feeders disconnected. Keep
that state through installation and qualification of the independent gate.
No command, HUD value, software latch, timer or camera frame establishes
galvanic isolation. No firmware can enforce an output during its own upload.

## What requires a stop

| Operation | Current behavior | Required boundary |
| --- | --- | --- |
| Prepare, analyze, replace idle campaign clients | One conductor stays up. No local grant means no autonomous authority. | No service restart or feeder change. Check the previous session ended. |
| Replace a live driver or supervisor | Missing renewal expires. A new writer cannot inherit its predecessor's lease. | Stop, verify rest and revoke before any new grant. Never recover automatically from E-stop. |
| Restart, crash or update conductor | Shutdown requests zero for manual and autonomous owners when ROS is available. A crash can leave the last PWM active. | Independent isolation until qualified. No hot replacement. |
| Stop or replace Telemetrix, reconnect USB, restore cache | Best effort zero on orderly stop. D5 is restored at zero before other outputs. Live duty is never queued for replay. A fresh post-restore zero is required. | Same isolation. A serial open can reset the Uno. |
| Reset, bootload, flash or power-cycle the Uno, reboot Station | The MCU may reset or stay powered across host loss. Neither path proves output off. | Same isolation. Keep driver power and both feeders isolated throughout. |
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

## Independent hardware required for connected operation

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

## Pulse qualification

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

Test every operation in `traction/qualification.py` at idle, after both
directions and latched. Repeat at different PWM phases. For active cases,
use the dummy load, establish the scripted fault, measure time to gate
drop and contact opening, and review the entire transition separately.
Keep the downstream test feeders isolated. Add negative controls for a
stuck heartbeat, welded contact, broken sense wire, failed power rail,
unplugged USB, incomplete serial frame, held manual controls, delayed
commands and loss of either lease. Test cold and warm boot and adverse
startup ordering. Stop on missing evidence or an unexpected output.

Retain native scope data, calibration, hardware and software revisions,
timestamps and the fault/recovery markers. Export synchronized run-length
CSV files named `OPERATION-STATE.csv` with first line `rate_hz,10000000`
(or actual higher rate), followed by the exact HEADER in the module.
Each row covers consecutive samples starting at zero. All channel fields
are binary. `driver`, `near` and `far` are above-threshold magnitudes.
`open_a` and `open_b` are independent open indications. `healthy`
requires no dropped acquisition and working monitors. Inject low and high
monitor references in `calibrate` and `check`. Use `pre` for the initial
state, `isolated` after verified inhibit, `test` for the full operation,
and `post` through at least two seconds after recovery and attempted stale
replay. Include at least a second each of `pre` and `isolated`.

```bash
python3 oasis_control/oasis_control/traction/qualification.py "$capture" > matrix.csv
```

Missing traces, discontinuity, unverified levels and single-sample
excursions block acceptance. The screen cannot verify stimulus timing,
instrument accuracy, full analog waveforms or safety response time by
itself. Release only the specific hardware, software and operation tested
after reviewing the native traces and verifying independent fault handling.
