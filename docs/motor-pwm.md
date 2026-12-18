# Conductor PWM continuity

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
