# One supervised checkerboard clearance

This is one forward experiment. The right trigger moves the reference car
left. A positive autonomous target uses that same direction. Confirm polarity
on the isolated installation. The runner has no reverse, lap, boost, retry or
motor selection logic. The motor ID and wagon description label the recording.

**Keep both feeders disconnected through bench validation.** Use the
[Station activation checklist](train-traction.md#activation-checklist).
The default launch has no policy file, no authority and no experiment clients.
Only the existing conductor controls the motor pins. Never launch a second one.

## Operator sequence

1. Have a second observer or a physical means of checking the car. Check
   both bogies, pickups, the rebuilt body, stressed joints and grade near the
   board. Clear the left straightaway. Contain the train away from edges and
   clear people and pets. Confirm the PS5, B and power isolation are available.
2. Obtain separate permission to connect and energize the rails **after**
   successful disconnected checks. Standby itself gives no movement authority.
   Leave the controls neutral for startup and select free mode.
3. Wait for the positioning prompt. Place the car over the board or drive it
   there manually. Release all controls. Station requires continuous placement,
   zero command, zero duty and measured differential voltage within ±0.10 V for
   at least two seconds. Verify rest by observation.
4. When **LEGO AI is READY** appears, press and release A once with every
   other control neutral. A held before READY cannot confirm. B still toggles
   E-stop. During READY, moving the controls or uncovering the board loses
   readiness. Return to neutral and wait for a new prompt.
5. During execution keep controls neutral. Deliberate input cancels through
   Station. Use B for an emergency or `train estop` to engage the latch.
   Only a deliberate operator action can clear it. `train stop` ends a
   manual recording and has no motion effect.
6. Confirm the board is clear and watch for rolling or instability. Check
   software zero and fresh measured feedback separately. Record actual rest,
   direction, cutouts or an unsuccessful start by hand. A visible board can
   also mean someone picked up the car or the detector missed a frame.

## Standby and authorization

Run all commands on Station using the same reviewed overlay, local clocks,
Fast DDS settings and private filesystem. The standard `train` workflow runs
`python3 -m oasis_control.cli.train_cli` from its checkout. Use the module
directly when validating a staged overlay to avoid shadowing it with an older
checkout. The following examples use that module. Select a new private run
directory for every attempt. In each terminal source the normal OASIS
environment and the reviewed overlay, then set the same variables.

```bash
source ~/Documents/oasis/ros-ws/oasis-lyrical/install/setup.bash
source ~/.local/state/oasis/train-phase2c/clear01/install/local_setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export RUN="$HOME/.local/state/oasis/train-phase2c/bench01"
export MODE=disconnected
umask 077
mkdir -p "$RUN"
```

Use the driver terminal for the recorder and experiment.

```bash
python3 -m oasis_control.cli.train_cli test clear --mode "$MODE" \
  --motor 06 --wagon 'rebuilt reference boxcar' --approval "$RUN/approval"
```

Use a second terminal for supervision. Retain its log alongside the bag.

```bash
set -o pipefail
python3 -m oasis_control.cli.train_cli supervise clear --mode "$MODE" \
  --approval "$RUN/approval" 2>&1 | tee "$RUN/supervisor.log"
```

Neither role sends anything on startup. Compare both printed identities to
the two publishers reported by Station. Use the driver and supervisor node
names and full 16-byte GIDs. Fast DDS identity pinning assumes a trusted graph.
The private approval file coordinates the two processes. It cannot protect
against a compromised account, forged reports or a hostile ROS graph.

```bash
ros2 topic info /oasis/station/traction_command --verbose
read -r -p 'Verified driver GID (32 lowercase hex digits) ' DRIVER
read -r -p 'Verified supervisor GID (32 lowercase hex digits) ' SUPERVISOR
cat > "$RUN/policy.yaml" <<YAML
/oasis/conductor_manager_telemetrix_station:
  ros__parameters:
    autonomy.enabled: true
    autonomy.driver_gid: "$DRIVER"
    autonomy.supervisor_gid: "$SUPERVISOR"
    autonomy.max_voltage: 2.2
    autonomy.acceleration: 1.0
    autonomy.deceleration: 2.0
    autonomy.settle_seconds: 2.0
YAML
```

While physically isolated, verify a single conductor, E-stop inactive,
neutral controls, zero duty and fresh near-zero measured voltage. The
[restart guard](train-restart.md) retains stops across service changes.
Never use a restart to clear one. On this Station,
the existing unit sources `OASIS_ENV`. Inspect the unit before using this
temporary override. Preserve its remappings, normal polarity and discovery.

```bash
systemctl cat oasis_control.service
cat > "$RUN/setup.bash" <<'SHELL'
source "$HOME/Documents/oasis/ros-ws/oasis-lyrical/install/setup.bash"
source "$HOME/.local/state/oasis/train-phase2c/clear01/install/local_setup.bash"
SHELL
drop=/run/systemd/system/oasis_control.service.d
sudo -n mkdir -p "$drop"
printf '[Service]\nEnvironment="OASIS_ENV=%s/setup.bash"\nEnvironment="OASIS_TRACTION_POLICY=%s/policy.yaml"\n' \
  "$RUN" "$RUN" | sudo -n tee "$drop/zz-train-clear.conf"
sudo -n systemctl daemon-reload
sudo -n systemctl restart oasis_control.service
ros2 topic info /oasis/station/traction_status --verbose
ros2 topic echo /oasis/station/traction_status --once
```

Check one publisher, `enabled=true`, no grant or active session, free mode,
fresh feedback, no faults, no E-stop, neutral controls and zero output.
Before approving, keep the same writers running. Both processes verify the
publisher set, read the actual conductor's limits and identities and pin the
status publisher. Standby expires after five minutes. Never edit an old
approval or reuse a stale pair.

```bash
printf 'clear %s %s %s\n' "$MODE" "$DRIVER" "$SUPERVISOR" > "$RUN/pending"
mv "$RUN/pending" "$RUN/approval"
```

Only for an explicitly authorized powered attempt, prepare **new** standby
processes, a new directory and policy while still isolated. Set `MODE=live`
in both terminals. Verify idle again, then have the operator connect the
inspected and contained track at zero power before creating the approval.
The mode is an operator assertion. There is no feeder-isolation sensor.

For cancellation remove the approval file, interrupt either terminal or
use the PS5. Confirm all outputs, wait for post-stop recording, then isolate
both feeders for maintenance. Verify that the latch is clear by operator
action before restarting. Remove just this override.

```bash
rm -f "$RUN/approval"
sudo -n rm -f /run/systemd/system/oasis_control.service.d/zz-train-clear.conf
sudo -n systemctl daemon-reload
sudo -n systemctl restart oasis_control.service
systemctl status oasis_control.service --no-pager
```

The drop-in survives a service restart until removed. It disappears at
reboot. Check `enabled=false` on the normal Phase 2B or later overlay.
An older baseline has no status topic. Verify its actual executable, one
pin writer and idle `traction_state` and `conductor_state` instead.

## Limits and evidence

- The driver requests **+2.2 V** only. The conductor ramps at 1 V/s,
  with a 2 V/s downward slew available. An explicit stop requests immediate
  zero. The first visible sample after execution begins ends the attempt.
  No debounce or extra travel is added. Each role has a four-second budget
  including ramp time. The supervisor starts its clock at validated
  confirmation. The driver waits for a subsequent accepted permit. Executor
  and transport delays preclude a hard real-time stopping guarantee.
- These are provisional software settings. The independent checks include
  forward sign, duty conversion, requested and limited voltage, ramp
  envelope and a +3 V measured ceiling. The settled band allows readings
  down to −0.10 V. Hardware failure, board clearance and momentum may
  occur between samples. A stalled car does not get a higher target.
- Each participant observes raw PS5, board, paired A3/A4, conductor, two
  meters and Station status. Source time, native header age when available,
  publisher continuity and monotonic deadlines are checked at 250 ms.
  Each feeder must be OK, finite and free of overcurrent. Pairing tolerates
  one nominal 100 ms scan. A0 clipping is preserved and excluded. RMS
  currents stay separate. Reverse active power and RC settling limit
  inference. No learned event can engage or clear E-stop.
- Permits, heartbeats and active setpoints renew at 80 ms intervals.
  Each role checks its own decisions by GID, sequence and operation.
  Epoch change, expired permission, manual takeover, invalid or stale data,
  recorder failure, a missing acknowledgment or loss of approval terminates
  the attempt. Station still enforces all three 250 ms leases and neutral
  recovery locally. Never restart a failed attempt automatically.

## Capture and offline checks

The driver's default root is `~/train-data/experiments/clear/sessions/`.
On Station check for competing compilation and inspect callback gaps over
a full window before admission. A single fresh sample can hide a recent
overrun. Compare the source, DDS receipt and processing times in
`samples.jsonl` if a stream times out. Keep all 250 ms limits unchanged.

Both roles dispatch the required streams before servicing the recorder.
During a lease the driver checks its 10 ms polling budget after each
recording-only stream. On overrun it returns to supervision and resumes
the other capture streams in rotation. A slow callback can still overrun
this budget. DDS queues are finite. Check sequence gaps and observed
times before interpreting a run.

The bag writer runs in a separate process. It keeps five seconds before
READY or an earlier terminal event, then records through four seconds
after termination. `experiment.jsonl` retains sparse session and ownership
transitions outside that window. A hard kill can lose unflushed samples.
Preserve the supervisor's independent log. ROS bag data includes serialized
native messages, receipts and the request stream. Never play these bags
on a live ROS graph. The existing passive recorder still excludes commands.

The manifest distinguishes zero request and duty, measured near-zero
voltage, final visibility and unobserved physical rest. The closed bag
produces `samples.jsonl`, events, passage tables and an offline `shadow/`
incident log. Rebuild derived data with `train derive SESSION`. Run
the independent shadow replay on the original lossless export with
`train watch --replay SESSION`.

```bash
cd ~/Documents/oasis
ROS2_DISTRO=lyrical tox
~/.local/state/oasis/train-prune/20261213T021611Z/test-originals.sh
python3 -m pytest -q --rootdir=oasis_control oasis_control/integration/train_bag.py
python3 -m pytest -q --rootdir=oasis_control oasis_control/integration/clear_dispatch.py
python3 oasis_control/integration/isolated_traction.py
python3 oasis_control/integration/isolated_clear.py
```

The native simulations use localhost domain 187, unique namespaces, a
simulated motor and synthetic reports. No physical pin publisher is created.
