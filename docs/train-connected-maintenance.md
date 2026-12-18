# Station with both feeders connected

**Engineering status • blocked before installation**

There is no independently controlled disconnect or pulse recorder at
Station. No connected operation has been qualified. The last isolated Uno
verification covers firmware contents. It cannot say what reached either
feeder during boot. Keep the existing boundary until the permanent equipment
and the specific operation pass commissioning. No routine plug cycling is
part of the proposed design.

## One permanent installation

The adapter label reads **12 V DC, 5 A** (60 W nominal). The 2 A line
describes the AC input. The label gives neither a guaranteed short-circuit
limit nor the transient or regenerative current. The clipped input ADC
cannot establish these. The picture also cannot identify the driver revision
or prove how the feeder cables branch.

Before choosing final devices, trace both conductors with all energy sources
isolated. Confirm the actual Pololu board, connector pinout, supply polarity,
branch point, meter returns, USB paths, stored energy and any alternate
source through the track. Record continuity from each output to each feeder.
Confirm no meter or sense return can bypass a disconnect. Preserve separate
feeder metering. Never tie two possible bridge outputs together.

For **one confirmed common H-bridge**, place a single guarded low-voltage
module in Station before the feeder split. Both feeder plugs stay installed.
The final circuit and construction drawing require electrical review.

```text
12 V source → DC protection → H-bridge OUTA and OUTB → K1 → K2 → split
                                   │                            ├─ Station meter → rails
                          bridge differential                   └─ far meter → rails
                                                               sense both pairs
Uno PWM → default-low gate → driver PWM       K1 and K2 each break both legs
Uno DIR → defined level    → driver DIR       independent mirror inputs A and B

separate supply → monitor + window watchdog + dominant trip latch
                       │         │         │
          separate coil drives   PWM block  hard stop and independent fault log
                       │
            authenticated link to a coordinator outside Station
```

If the outputs already diverge and cannot be intercepted together, use two
series isolation stages **per independent pair** or properly rated multipole
equivalents. Preserve conductor polarity and interruption of both legs.
The running rails can electrically join the two feeders. Voltage measurements
alone cannot prove both paths opened. Test one branch at a time into separate
loads, then verify the normal interconnected configuration.

### Minimum functions for this design

| Quantity | Permanent equipment and acceptance check |
| --- | --- |
| 2 | Independently driven normally open DC motor contactors K1 and K2, each with two power poles and its own normally closed mirror contact. Either alone must interrupt the worst credible bidirectional load. Test each opening separately, feedback wiring faults and a simulated welded pole. |
| 1 | Independent monitor with its own regulated supply, brownout detection, external window watchdog, persistent trip memory, hardwired stop and separate coil drivers. Losing Station, USB, network, monitor power or the watchdog must remove enable. An upstream loss must be safe even if everything loses power together. |
| 1 | Default-low PWM gate at the driver with a defined direction bias and hardware veto from reset, maintenance, fault, stop and watchdog. Monitor raw and gated PWM, direction, Uno reset and driver faults. Prevent back-power in every supply order. |
| 3 | Independent differential measurement channels for the bridge and each feeder with bipolar threshold detection, continuity checks and sticky fast pulse capture. Detect loss of instrumentation separately from a quiet input. |
| 1 set | Protected DC wiring, branch protection, coil suppression, validated inductive energy handling, enclosure, test points and keyed fixture interface. Size protection from measured fault current, wiring and delay. Leave the mains adapter sealed. |

One commissioning setup can be borrowed. Use independently powered synchronized
acquisition with isolated differential inputs, logic channels, two contained
representative dummy loads, a limited source and a calibrated pulse injector.
Keep the runtime inhibit, mirror feedback and pulse alarms permanently installed.

**Component candidates for review.** Siemens lists 20 A at 24 V DC for one
DC-3/DC-5 path on the [3RT2016-1BB42](https://media.distributordatasolutions.com/siemenscomplete/2023q2/documents/9ad4d6beaceb48bd29ef2c3a4b3ea2bd5c63adfd.pdf#page=3).
The [coil data](https://data.spangler-automation.org/ENGLISH/DATA-SHEETS/Siemens/SIE.O.3RT2016-1BB42.pdf#page=4)
indicates a 24 V DC coil and one NC auxiliary. Verify the actual mirror
configuration against the [SIRIUS manual](https://support.industry.siemens.com/dl/files/557/60306557/att_918315/v1/manual_SIRIUS_contactors_3RT_en-US.pdf#page=23).
This option needs a separate 24 V control supply. Verify interruption at
the actual polarity, PWM and inductive load, minimum switching current,
feedback wetting current, fault coordination and suppressed dropout time
before procurement. A resistive current rating by itself is inadequate.

The [TPS3430](https://www.ti.com/product/TPS3430) illustrates the external
window watchdog. Strap the watchdog into an enabled configuration and
latch a timeout even after its output recovers. The
[SN74AHCT1G08](https://www.ti.com/product/SN74AHCT1G08) illustrates the logic
gate only. Verify supply ramp and partial-power states on the final board.
The [Pololu 18v15](https://www.pololu.com/product/755) assumed in OASIS has
a floating DIR input and uses 5 V logic. RESET defaults high and asserting
it clears fault flags. Record faults separately. PWM low brakes through the
bridge. Only the open power contacts interrupt the feeder paths.

## What has to stay independent

A coordinator on a different host such as MegaPegasus can survive a Station
reboot. The independent module must still drop enable on loss of that host.
It must own the boot generation, exclusive transaction lock, one-use
challenges, permit deadlines, measured feedback and stop record. Neither a
persistent GPIO level nor a free-running heartbeat proves a healthy owner.
No ROS service, firmware pin, Home Assistant scene or UPS command can issue
its own isolation proof.

Default to open with PWM blocked during every reset and undervoltage.
Tie Uno reset and withdrawal of a valid run permit to the veto in hardware.
Detect missing conductor and supervisor traffic independently. Renew a
windowed watchdog only after a successful safety scan. Validate the worst
combined time from a lost renewal through gate cutoff, contact travel,
arcing and decay. If an owner dies while powered, current may persist until
detection. Measure that interval. Never assume it is zero.

Separate four conditions.

- **Maintenance** is a persistent exclusive inhibit. A matching release
  transaction may only return to electrically disarmed idle.
- **Disarmed idle** keeps both contactors open. No motor authorization is
  inherited. A new arm needs a separate, current owner and a completely
  fresh zero, neutral and direction sequence.
- **E-stop or safety fault** overrides both. Preserve the existing PS5 B
  behavior whenever the conductor is available. Retain a local stop while
  it is down. Never synthesize B, clear fault memory, seed a clean token,
  downgrade an unknown crash latch or automatically acknowledge a real stop.
- **Running** requires a verified new permit, healthy independent sensors,
  fresh manual input or the authorized autonomous pair, and proven closed
  contact transitions before PWM. Trip on contradictions. A stale permit,
  a returning heartbeat or a restarted client cannot re-arm.

## Software transaction

The OASIS module `oasis_control.traction.maintenance` implements the
coordinator policy. Its production qualification list is empty. There is
no installed device adapter, automatic live actuator or connected CLI.
The simulated adapter is confined to tests. Never use `flash-isolated`
as a connected entry point. Direct shell and systemd access remain outside
this coordinator until the electrical veto and integration are commissioned.

1. Pin one operation, hardware manifest and exact before/after software
   manifests. Stage builds and validate signatures before requesting
   maintenance. Reject unqualified combinations before any device I/O.
2. Demand exclusive HOLD. Withdraw all prior enables. Require authenticated,
   generation-bound positive readback of both contacts open, PWM gated low,
   three quiet differential channels, healthy monitors and no fault. Revoke
   grants and command zero. Observe one second of continuous isolation and
   passive neutral Station health before the job starts.
3. Run a single nonblocking job bound to the same transaction. Renew the
   proof with unique challenges, strictly increasing device samples and one
   monitor boot ID. Allow Station to disappear only during the job. The
   independent hold cannot expire into enable if the coordinator stops.
4. Verify the actual job result, restored build, fresh command epoch and,
   for a reboot, a new Station boot ID. Confirm fresh feedback, one conductor,
   sole bridge ownership, clean driver state, no previous owner, verified zero
   before forward initialization and neutral controller reports for two
   seconds. Check live data using the running service's ROS message overlay.
5. With no stop, request disarmed idle exactly once and check the open
   contacts again. With E-stop asserted, keep HOLD. On an uncertain reply,
   interruption, hardware reset, lost proof or job error, request HOLD again
   and retire the transaction. Never automatically retry a destructive step.

The proof gap must be under 100 ms and the total job under ten minutes.
These are provisional coordinator limits. The independent watchdog and
electrical thresholds need their own measurements. The monitor must sample
after each challenge. The Station adapter must derive health from real
source timestamps and reject future, stale and duplicate messages. A fresh
host receipt cannot refresh an old measurement.

### Acceptance by operation

Every row remains unqualified for connected powered maintenance. These are
the minimum postconditions for the future adapter, in addition to the common
checks above. Qualification belongs to a particular assembly, operation and
software transition. Automatically stage and test new versions on a contained
fixture before admitting them. A release bundle must be verified outside the
target and cannot be generated by a passing CSV screen alone.

| Operation | Evidence required before disarmed idle |
| --- | --- |
| Conductor or dependent service restart | Correct invocation changed. One conductor, correct overlay, persistent stop state and fresh owner-free status. For unrelated services, no inadvertent traction process replacement. |
| OASIS update | Reviewed hashes of running code and active overrides. Restore exactly the initially active units in dependency order. Validate sensor, controller and camera consumers. Never roll back the latch file. |
| Telemetrix restart | One known serial owner and a new live bridge. No queued nonzero replay, fresh handshake and sensor callbacks. |
| Uno reset | Reset observed externally. Quiet through bootloader, initial zero before forward, tested watchdog and invalid-write inhibition. |
| Uno flash | Use the existing conductor Uno build and simulation, lock, approved serial identity, backup, Telemetrix upload target, readback and bootloader comparison. Independently guard the full programming window. Keep ambiguous uploads inhibited. |
| Station reboot | New boot ID, retained independent hold, zero through service ordering and no old grant. Recover locally on the coordinating host without relying on Station for the inhibit. |
| Replace driver or supervisor | End the old lease. Verify both old writers are powerless and new identities match a fresh bounded grant. No simultaneous conductors. |
| Resume authorized campaign | Recheck remaining authorization, time and trial budget, camera pose and rest, both paths, fresh inputs and supervision. Issue a new epoch only from a known checkpoint after clean maintenance. Never replay a setpoint, interrupted leg, E-stop or cancellation. |

## Commission once, qualify by evidence

Install and inspect the module during one isolated service window. With
the train physically excluded, prove each contact and sensor separately,
including one failed channel, backfeed, a stuck heartbeat, power cycling,
a failed coordinator and loss of the interlock itself. Use safe fault
injection on the fixture. Do not create a real short or weld a contact.

Follow the [recorder specification](train-restart.md#pulse-qualification).
Use at least 10 MS/s **simultaneously on each channel**, including through
reboot. Verify a calibrated minimum detectable amplitude and width at both
polarities and the actual common mode. Avoid ground clips across bridge
legs. Follow [Tektronix differential measurement guidance](https://www.tek.com/en/documents/application-note/make-safe-and-accurate-measurements-high-voltage-probes).
Review native traces at the reset edge and final idle transition as well
as the full held interval. Repeat the matrix across load and timing corners.
The test must also show that a stale message, a held trigger, a reset or
an E-stop during release cannot close contacts.

Before admitting the as-built installation, verify both final feeder paths
connected in their normal topology with rolling stock physically excluded
and independent recording active. Demonstrate the clean automatic cycle
end to end with no plug handling and no per-run approval. Retain evidence
of each specific operation. Continue to use physical isolation for wiring,
interlock replacement or programming, failed feedback and unresolved faults.
Hardware failure may require repair. There is no safe software fallback to
silence, a missing pulse recorder or a guessed disconnect state.
