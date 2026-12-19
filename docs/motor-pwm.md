# Conductor PWM continuity

See the [installed wiring, isolation points and fault response](station-traction.md).
Only the configured reset PWM pin (Station D5) has this contract. Startup
and reconnect restore the pin at zero before replaying other configuration.
Motor topic writes received during replay are discarded. The persisted
value is always zero. Servo, fan, digital, effect and nonzero service
commands cannot substitute for a live motor publisher.

The producer initializes zero and forward and refreshes idle zero from
the existing input timer. The timer never repeats active duty. A live
direction change requests zero first. D4 and D5 remain separate topics.
The firmware inhibits a direction change under load until another zero.
A command publication cannot verify pin state.

A fresh zero newer than bridge restoration identifies the live Fast DDS
writer. Each nonzero command must advance source time, have the same
valid 16-byte writer ID and remain younger than 100 ms through serial
dispatch. A 250 ms gap or invalid continuity requires a new zero.
A stale zero can stop but cannot arm. A zero service call also disarms.
Use same-host timestamps. Unsupported middleware identities fail closed.
This is a continuity check, not publisher authentication.

The bridge truncates duty × 1023. The Uno accepts motor counts 0–255.
Other pins retain their existing scaling. On shutdown the bridge tries
a final zero before disconnecting. The MCU watchdog remains independent.
The simulator and host tests do not assess output during the bootloader
or physical reset. No connected maintenance guarantee follows.

## Station software replacement

The [Station transaction](../oasis_tooling/scripts/station/replace.sh)
uses the [systemd descriptor store](https://www.freedesktop.org/software/systemd/man/255/systemd.service.html#FileDescriptorStorePreserve=).
While the operating system and USB device remain up, one duplicated
open file description spans exit, install, restart, automatic retry and
rollback. PID 1 never reads or writes. A runtime target dependency keeps
the stopped unit loaded. Preserve both the store and the dependency.
During migration only, validate the running owner, by-id device, serial
settings and DTR and duplicate its descriptor with pidfd_getfd. Subsequent
starts require named fd 3, correct device, 115200 baud and nonblocking
mode. The [transport](../oasis_drivers_py/oasis_drivers/serial/inherited.py)
never opens a port, toggles DTR or restores nonzero duty.

Shutdown sends zero before stopping reports when possible. Abrupt loss
relies on the independent watchdog. Restoration waits past expiry, clears
partial parser input with paced zeros, stops reports and drains queued
USB data. Verify board ID and uptime, send zero, check protocol version
and features, clear subscriptions and reconfigure reporting. Do not use
RESET_DATA on a running board. Rewinding its sampling origin caused a
burst of overdue scans, stale responses and repeated ping failures.
A protocol version cannot identify a firmware image. Require complete
fresh A3/A4 scans and the single writer after control initialization.

The [Uno R3](https://store.arduino.cc/products/arduino-uno-rev3) can
reset on serial open through DTR. During reset D5 is an input. The
[Pololu 18v15](https://www.pololu.com/product/755) specifies a low PWM
default and braking at PWM low for either direction. The archived
512-byte boot section uses PB5 for the LED and showed no PD5 drive.
The matching firmware initializes inactive. This supports expected
braking with intact wiring and bias. There is no high-bandwidth capture
of the installed input during reset, USB or supply transitions. The
warm procedure avoids that sequence. Loss of the last descriptor,
device removal or reboot leaves the bridge unable to start. A qualified
cold connection needs independent evidence through reset or an inhibit
covering both feeds. Never clear the store to repair a software failure.
