# Conductor PWM continuity

See the [installed wiring, isolation points and fault response](station-traction.md).
Only the configured reset PWM pin (Station D5) has this contract. Startup
and reconnect restore the pin at zero before replaying other configuration.
Motor topic writes received during replay are discarded. The persisted
value is always zero. Servo, fan, digital, effect and nonzero service
commands cannot substitute for a live motor publisher.

The producer initializes and refreshes zero without changing D4. Clearing
the operator latch also leaves the selected direction alone. The timer never repeats active duty. A live
direction change requests zero first. D4 and D5 remain separate topics.
The firmware inhibits a direction change under load until another zero.
A command publication cannot verify pin state. D4 topic delivery must be
fresh, identifiable and ordered with respect to D5. The bridge revokes
pending PWM, writes zero on the same serial stream and invalidates the
previous writer window. D4 services and deferred selections during
restore are disallowed. Re-arming requires a subsequent live D5 zero.
See [resident direction commissioning](station-operation.md#attended-local-direction-commissioning)
for physical rest, direction readback and signed output checks.

A fresh zero newer than bridge restoration identifies the live Fast DDS
writer. Each nonzero command must advance source time, have the same
valid 16-byte writer ID and remain younger than 100 ms through serial
submission. A 250 ms gap or invalid continuity requires a new zero.
A stale zero can stop but cannot arm. A zero service call also disarms.
Use same-host timestamps. Unsupported middleware identities fail closed.
This is a continuity check, not publisher authentication.

The bridge truncates duty × 1023. The Uno accepts motor counts 0–255.
Other pins retain their existing scaling. On shutdown the bridge tries
a final zero before disconnecting. The MCU watchdog remains independent.
The simulator and host tests do not assess output during the bootloader
or physical reset. No connected maintenance guarantee follows.

### Withdrawal and the first byte

The ROS executor and the Telemetrix event loop are separate threads.
Publication, middleware arrival, admission, enqueue, dispatch and the
first successful tty write are distinct events. Trace the DDS source
timestamp through each renewal. Pairing by PWM count alone can attribute
a late write to a renewal that was discarded.

The Station bridge revokes pending positives on zero, D4, writer loss,
invalid continuity, disconnect and shutdown. The async encoder carries the
connection's stop generation and monotonic deadline to the inherited tty.
A short lock orders revocation against the last check and nonblocking
submission. Would-block before the first byte releases the lock and
requires revalidation. After any byte is committed the sole writer finishes
the frame in order. A permanent partial-frame failure invalidates the
transport. Reconnect uses the existing parser recovery and fresh zero.
Neither Python scheduling nor the UART provides a hard real-time guarantee.
The independent Uno inhibit still bounds lost renewals.

## Station software replacement

While the operating system and USB device remain up, one duplicated
open file description spans exit, install, restart, automatic retry and
rollback. PID 1 never reads or writes. A multi-user target dependency keeps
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
warm procedure avoids that sequence. A missing descriptor during normal
operation or device removal blocks the bridge. Never clear the store to
repair a software failure. For a reset or ordinary serial open, establish
inactive output independently or inhibit both feeds.

## Station boot

The retained file description expires on OS shutdown. Keep
`oasis_drivers@bridge.service` and `oasis_control.service` enabled on disk.
The bridge's [systemd condition](../oasis_tooling/scripts/station/95-uno-boot.conf)
runs [boot.py](../oasis_tooling/scripts/station/boot.py) before its normal
launcher. A populated store always takes the warm path. An empty store
allows one attempt while systemd is starting. The marker in `/run`
limits attempts. It carries no electrical clearance. Inhibit both feeds
when qualifying changes to USB, kernel or power behavior.

The helper checks the exact idle Uno and the installed CDC ACM module.
On Linux 6.8 [USB probe](https://github.com/torvalds/linux/blob/v6.8/drivers/usb/core/driver.c#L327-L329)
prefers dynamic IDs. The optional [reference pair](https://github.com/torvalds/linux/blob/v6.8/drivers/usb/core/driver.c#L73-L89)
copies driver flags. Rebinding the communications interface with
[20df:0001's single quirk](https://github.com/torvalds/linux/blob/v6.8/drivers/usb/class/cdc-acm.c#L1678-L1679)
[suppresses control-line requests](https://github.com/torvalds/linux/blob/v6.8/drivers/usb/class/cdc-acm.c#L126-L135)
while retaining line coding and data. The temporary match is removed
immediately. An unknown module requires rechecking this behavior. There
is no fallback to an ordinary opener. As ubuntu the helper latches stop,
opens the tty once, sets exclusive access and 115200 baud, then passes it
to PID 1 as `uno`. The normal bridge performs its usual identity check,
zero and restoration. A host boot grants no authority to move.

For initial installation on a verified retained-tty release, run from
`oasis_tooling/scripts/station` in a marked Station shell under the
Station maintenance lock. Keep the privileged helper root-owned.

```sh
exec 9>"$HOME/.local/state/oasis/station.lock"
flock -n 9 || exit 1
sudo -n install -Dm644 boot.py /usr/local/libexec/oasis/boot.py
sudo -n install -Dm644 95-uno-boot.conf \
  /etc/systemd/system/oasis_drivers@bridge.service.d/95-uno-boot.conf
sudo -n systemctl daemon-reload
sudo -n systemctl enable oasis_drivers@bridge.service oasis_control.service
systemctl is-enabled oasis_drivers@bridge.service oasis_control.service
exec 9>&-
```

On 18 December 2026 Station boot `e494a67e` used 6.8.0-1068-raspi.
Both feeders were reported disconnected. At 40.51 and 40.72 s after
boot, usbmon saw 9600 then 115200 line coding, zero SET_CONTROL_LINE_STATE
requests and zero lost text events in the 32–117 s window. At 190.20 s
the bridge read Uno uptime 205.51 s, excluding a reset at open. This
does not cover power loss, a defective driver or physical pin transients.
With high storage pressure the first probe timed out. Bridge v12 and
control v26 reached fresh supply feedback without restarts. The camera
recovered after four watchdog retries. The full check at 270 s confirmed
one writer, one active serial owner plus PID 1, fresh camera, both
meters, zero duty, zero differential and latched stop. Fifty A0 scans
ranged from 674 to 685. All 25 fresh Kodi queries showed 12.0–12.1 V
on Station. During discovery a cached value survived with no fresh
sample. Check `IsActive(2)` and the two-second property at the consumer.
See `~/.local/state/oasis/train-rc` on Station for the boot journal and
raw scans.

### Falcon serial ownership

Falcon has a separate [retained engineer bridge](../oasis_tooling/scripts/falcon/README.md).
It uses the same descriptor handoff and warm protocol recovery without a
traction pin. Only Falcon requests the conventional first-open DTR reset
on a cold host boot. Its BNO086 and camera stay with the driver launcher.
