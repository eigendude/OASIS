# Supervised train traction · Phase 2B

**Disabled by default.** The shipped launch has no autonomous writers or
activation settings. It never runs an experiment. The Station conductor is
the only route to the existing PWM and direction publishers. The watcher
continues to run in shadow mode.

## Operator experience

The [one-shot clearance client](train-clear.md) requests a session. It can
keep that request alive while you place the boxcar by hand or drive it over the checkerboard with the
usual PS5 controls. In positioning, manual ownership and mappings stay in
effect. The request alone never reserves the motor.

1. Leave the boxcar over the board and release the controls. Station looks
   for at least three hidden frames spanning 100 ms, then requires **2.0 s
   continuously** with the board hidden, free mode, no E-stop or neutral
   gate, fresh telemetry, neutral controls, zero requested output and duty,
   and measured differential voltage within **±0.10 V**. Finish park, kid
   or hold mode before confirming. The voltage band is provisional, twice
   the existing 50 mV measurement deadband. The sensor has substantial RC
   lag. These observations cannot establish physical rest.
2. Wait for **LEGO AI is READY** on the live `train watch` terminal, in
   Station's log or on the client's status stream. In one serialized
   decision Station gives up the manual claim, clears old neutral reports,
   reserves zero output and enters READY.
3. Press and release **A** with the other controls neutral. A held during
   positioning keeps resetting the dwell. In READY, A only confirms.
   A press and its release are separate events. No other button was
   assigned. Confirmation alone sends no motor command.
4. The approved client can now submit a fresh voltage request. Station
   checks the same occlusion, controller, electrical feedback, ownership
   and safety gates again before the first nonzero software output. A
   board crossing is expected after starting. Visibility then stops being
   a placement constraint, though the stream must remain fresh.

In READY or before the first output, a trigger, X, stick deflection or
mode button returns the session to positioning. A visible board also
invalidates readiness. The offending input is consumed. Release the
controls before driving again. Another full dwell and fresh A cycle are
required. A second pad cannot confirm for the bound operator.

Once running, deliberate manual input cancels the session and requests
zero immediately. Release, cancellation, disconnection, expiry and E-stop
discard the session. A new neutral report is required after giving up
reserved output. Holding a trigger through a stop cannot restart the train.
A pending request that never held the motor cannot stop an unrelated
manual driver by expiring. **B remains the emergency toggle** on any
recognized controller in every phase.

| Command | Effect |
| --- | --- |
| `train estop` | Request Station's latched stop. A positive reply acknowledges the software latch. An unavailable service or absent acknowledgment returns failure. |
| `train stop` | Finish the active recording only. |
| `train start`, `train status` | Start or query a passive session. |
| `train watch`, `train mark` | Observe and annotate. The live watch prints phase prompts and saves transition records. |

No client service can clear E-stop. Calling the stop service again leaves
it latched. The [restart guard](train-restart.md) starts inhibited after
a latched stop, unclean exit or unknown previous state. Only the operator
can clear a latch through a fresh B edge followed by neutral controls.
An old Station without the new service cannot acknowledge `train estop`.

## Interface and ownership

All names below are relative to `/oasis/station`. Requests and status use
reliable, volatile ROS topics with depth 10. Transition events use depth 20.

| Name | ROS type | Contents |
| --- | --- | --- |
| `traction_command` | [TractionCommand](../oasis_msgs/msg/TractionCommand.msg) | Operation, token, positive writer sequence, creation stamp and signed voltage. |
| `traction_status` | [TractionStatus](../oasis_msgs/msg/TractionStatus.msg) | Owner and ID, phase, prompt, operator, selected mode, interlocks, grant, last decision, stop reason and output stages. |
| `traction_event` | `std_msgs/msg/String` | JSON transition with session, sequence, phase, reason, operator, Station Unix `stamp_ns` and `monotonic_ns`. |
| `engage_estop` | `std_srvs/srv/Trigger` | Engage-only call to `StationInput.engage_estop`, independent of ownership, readiness and PS5 traffic. |
| `traction_state` | `oasis_msgs/msg/TractionState` | Original schema and report stamps, unchanged. Keep using the original decision join for PS5 reports. |

The [client](../oasis_control/oasis_control/ros/traction_client.py) creates
one writer and a status subscription. Use a separate writer for each
role. `send(operation, token, voltage=0.0)` returns a sequence, with no
retry, timer, automatic acquisition or experiment behavior. Match the
returned sequence **and** the writer GID to a status decision. Check
`accepted`, `reason`, current epoch, session, phase and owner. Never act
on a prior acknowledgment alone. The last decision persists across
periodic updates even when a subsequent watchdog stop revokes the lease.

| Writer | Operation | Token and semantics |
| --- | --- | --- |
| Supervisor | `PERMIT` | Echo the current epoch to allow one session. Continue renewing independently. |
| Driver | `ACQUIRE` | Echo the permitted epoch with zero volts. Opens a pending session in `positioning`. Save the new session ID. Only READY transfers traction ownership. |
| Driver | `HEARTBEAT` | Renew the driver lease with the session ID, including while positioning. |
| Driver | `SET_VOLTAGE` | Use the session ID and a signed finite voltage after `confirmed`. Creation and transport times must both follow confirmation. Keep renewing even a constant setpoint. |
| Driver | `RELEASE` or `CANCEL` | End that session immediately. Use an explicit ramp to zero first if a gradual normal stop is desired. |
| Supervisor | `WITHDRAW` | Echo the epoch to revoke permission and end any session immediately. |

Every operation except SET_VOLTAGE requires exactly zero volts. The
status phases are `idle → positioning → ready → pressed → confirmed →
running`. The owner is `none` or `manual` during positioning,
`reserved` while awaiting the start, then `autonomous`. The transition
to running records first nonzero **software** duty. End events return to
idle and include the reason. Repositioning consumes any accepted setpoint.

A rejected early voltage request, duplicate, invalid operation, bad token,
clock violation or invalid numeric value from an authorized writer ends
its pending or active session. A competing unpinned writer cannot acquire
or renew. Missing writer identity or a competing use of the active
session token also fails closed. A fresh random epoch after revocation
prevents replay of the previous grant. A new request and human
confirmation are always required after termination.

## Timing and limits

- Each writer must supply strictly increasing positive sequences and
  strictly increasing header and DDS publication timestamps. Both stamps
  must be positive, no later than Station's Unix time and less than
  250 ms old. The older age is charged against the new monotonic deadline.
  Synchronize clocks. Simulated ROS time, missing Fast DDS identity, or
  a wall-time step over 10 ms relative to monotonic elapsed time inhibits
  or revokes control. A backward clock jump may require waiting for
  timestamps to advance beyond the last accepted writer values.
- Supervisor permit, driver heartbeat and a submitted setpoint each
  expire independently at 250 ms. Renew each applicable stream at least
  every 100 ms to leave transit margin. A heartbeat cannot extend a
  voltage request. A setpoint cannot replace a heartbeat. Confirmation
  times out 60 s after READY. Positioning can continue while supervised.
- The operator must keep supplying fresh reports. Station uses the existing
  250 ms manual watchdog and a 250 ms bound on operator reports, complete
  A3/A4 ADC scans and checkerboard publication age. FF1/FF2 assertions,
  increases in hardware fault counts and malformed scans invalidate
  supervision. Lost evidence cannot be used to finish settling. No learned
  alarm has stop authority.
- Station checks expiry before accepting renewals and on the conductor's
  50 ms steady timer. A nominal timeout is serviced within one additional
  tick plus executor delay. This is a software scheduling bound under a
  responsive executor. ROS delivery, host scheduling and hardware response
  have no hard real-time guarantee. Cancel, withdrawal, E-stop and active
  manual takeover request zero in their callbacks without a ramp.
- The autonomous voltage limit is symmetric. The existing calibrated
  conversion uses 0.020527 duty/V and a 0.001 duty deadband. Slew uses
  monotonic elapsed time capped at 50 ms per step. Reversal decelerates
  to zero first and only a later tick may apply opposite duty. A manual
  reversal also writes zero before changing direction. At startup Station
  commands zero duty and explicitly selects forward before accepting
  input. The bridge and MCU can outlive a conductor that stopped in
  reverse. Check differential polarity with the feeders disconnected
  after a direction fault. A signed duty field only reports software.
  Separate ROS pin topics have no cross-topic delivery acknowledgment.
  The original MCU watchdog and refresh logic are unchanged.
- Requested voltage is the raw autonomous request or the normalized
  manual request times 7.30 V before ordinary boost. Park already includes
  its profile. Limited voltage precedes the ramp and deadband. Ramped
  voltage and signed duty are software values. Use measured voltage only
  with fresh feedback. No physical PWM, wheel-speed or braking acknowledgment
  exists. Supply A0 can clip. RMS feeder magnitudes and poor reverse
  active-power readings cannot prove motor contact or derailment.

## Boundaries and verification

[StationInput](../oasis_control/oasis_control/input/station_input.py)
interprets the pad and handles B first. It still reports intercepted
inputs and does not change physical input capture for a reservation.
[Control](../oasis_control/oasis_control/traction/control.py) arbitrates
leases, neutral handoff and slew. It requires an injected authorization
policy. [Initialization](../oasis_control/oasis_control/train/initialization.py)
owns the operator state machine. [Placement](../oasis_control/oasis_control/train/placement.py)
tracks continuous evidence from the existing visibility stream.
[TractionEndpoint](../oasis_control/oasis_control/nodes/traction_endpoint.py)
binds those pieces on Station's serialized executor. There are no new
pin publishers, bag players or experiment runners.

The recorder stores both companion streams when available. A native
`traction_event` also becomes a timestamped `events.jsonl` transition.
The watch retains transition records in `transitions.jsonl` outside
incident windows. A best-effort observer may miss packets. Compare event
sequence numbers and keep the Station log. Older message overlays and
recordings remain usable without these optional streams.

From the OASIS checkout use an unsourced CI shell and a directory holding
the **twelve full original exports**, including the archived sessions.

```bash
TRAIN_FIXTURES="$original_sessions" ROS2_DISTRO=lyrical \
  tox --override testenv.pass_env+=TRAIN_FIXTURES
```

After building the updated messages, use the ordinary OASIS ROS overlay
in a separate shell. The simulation runs in domain 187 on localhost in
a random namespace. It substitutes an in-memory motor, creates no
StationManager and publishes no hardware commands.

```bash
source oasis_tooling/scripts/env_oasis.sh
set +u
source "$OASIS_INSTALL_DIRECTORY/setup.bash"
export PYTHONPATH="$PWD/oasis_control:$PWD/oasis_drivers_py:$PYTHONPATH"
export DYLD_LIBRARY_PATH="$OASIS_INSTALL_DIRECTORY/lib:${DYLD_LIBRARY_PATH:-}"
python3 -m pytest --rootdir=oasis_control -q oasis_control/integration/train_bag.py
python3 oasis_control/integration/isolated_traction.py
```

### Phase 2B results

- Against the pre-change checkout `dd5dbb4e`, identical replay clocks
  produced equal decision and final output traces for 54,917 controller
  reports and 48 synthetic free, hold, park, kid and B inputs. The extra
  intermediate zero on reversal is intentional. A cold replay can lack
  ownership history from before recording began.
- Separately, 51,156 of 51,189 accepted Station decisions joined to a
  recorded controller report by exact address and stamp. All matched
  requested command, target voltage, signed duty and direction, including
  10,559 nonzero commands. The other 33 lack captured input counterparts.
  This checks conversion at the accepted-report boundary.
- The [Motor 06 shadow regression](train-motor-06-regression.md) passed
  all twelve pinned exports with the original incident counts, including
  six contact-loss windows and redistribution on the S-curve and the
  **3 foot failure**. The roughly 580 ms to idle-like current does not
  establish a warning interval before physical rollover.
- Five isolated DDS sessions reached READY 2.14–2.22 s after request
  with synthetic 35 ms sensor updates and the default dwell. All 30
  transitions were logged. The runs ended by cancellation, a driver
  fault, stale feedback, supervision expiry and an explicit E-stop.
  These are simulation timings. No Station hardware was exercised.

## Activation checklist

**Live activation requires explicit authorization.** The default launch
does not load the following policy. The clearance runner is opt-in.
No lap or study client is included.

1. With the rails disconnected, build the reviewed `oasis_msgs` and
   `oasis_control` revisions on Station and the client/recorder using the
   project build scripts. Run the checks above. Confirm the installed
   bridge and MCU watchdog, direction ordering, fault flags and ADC
   freshness on disconnected output before considering a powered run.
2. Start the independent supervisor and driver in standby, with
   Fast DDS and synchronized clocks. Have them create their publishers
   without sending commands. Check
   `ros2 topic info /oasis/station/traction_command --verbose` at Station.
   Independently verify the endpoints. Convert each 16-byte writer GID to
   32 lowercase hex digits without separators. Keep those writers alive.
   GID pinning is a local allowlist. It provides no cryptographic identity
   or protection from a hostile graph. Restrict DDS access.
3. Configure the **one existing conductor** for that maintenance launch.
   Pass a private, one-run ROS parameter file to its process with
   `--ros-args --params-file /absolute/path/to/policy.yaml`, preserving the
   normal node name, namespace, remappings and motor polarity. For the
   project launch description, set `OASIS_TRACTION_POLICY` to the absolute
   parameter file path in that launch environment. Only the conductor
   receives it. Never start a second conductor. The following template
   deliberately has a disabled switch and empty identities.

```yaml
/oasis/conductor_manager_telemetrix_station:
  ros__parameters:
    autonomy.enabled: false
    autonomy.driver_gid: ""
    autonomy.supervisor_gid: ""
    autonomy.max_voltage: 3.0
    autonomy.acceleration: 1.0
    autonomy.deceleration: 2.0
    autonomy.settle_seconds: 2.0
```

4. Only for the authorized run, fill both GIDs and set the switch to
   true. These parameters are read-only at startup. The example voltage
   ceiling is a software default, with slew in V/s. Validate the vehicle
   and track separately. The ceiling must be positive and at most 7.30 V.
   Recreating a writer requires verifying and pinning its new GID.
5. Check one status publisher, `enabled=true`, owner none or manual,
   fresh feedback, clear fault flags and zero output. Start the passive
   watch and recorder. Verify the latch, neutral recovery, each expired
   lease, controller takeover and the prompt sequence with disconnected
   hardware. Keep output disconnected until separately authorized.
6. Follow the permit, request and human-confirmation sequence. On shutdown
   cancel, withdraw, verify zero at the software and measured outputs,
   isolate power and remove the one-run parameter override. Restart the
   normal single conductor only during maintenance and verify
   `enabled=false`. Never rely on a restart to maintain a stop latch.
