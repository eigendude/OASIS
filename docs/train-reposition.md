# Supervised checkerboard repositioning

For the separate adaptive launch profile, recovery criteria and setup
deadlines, see [Adaptive local repositioning](train-campaign.md).

The ordinary run waits for a fresh press and release of A after READY.
Preapproval covers one bounded session of at most five successful cycles.
Station requires 300 ms in READY and a newer neutral input before confirming
a preapproved session. Authority lasts through the approved cycles. A failed
cycle ends the batch, even if there are unused trials.
Manual positioning in free mode is available until the reservation.
B stays the operator E-stop toggle. AI can only engage the latch.
With a reservation, deliberate manual input aborts. Normal controls return
through the existing neutral interlock. Never use a restart to clear E-stop.

For successive campaigns use [persistent grants](train-campaign.md).
The temporary service overrides below apply only to older fixed policies.
Use the [restart qualification procedure](train-restart.md) for maintenance.

## Limits and evidence

Use the rebuilt reference car and the calibrated Station straight.
Record the installed motor number separately for every session.
Positive is left and downhill. Negative is right and uphill. The right-hand
motor climbs the wire bridge on return. The revised Motor 01 experiment
uses fixed targets of +2.20 V to limit downhill overrun and −2.95 V to
test the uphill grade. The earlier profile used +2.60 V and −2.80 V.
The manual Motor 06 observations of −2.9 to −3.5 V were measured voltages
with a different motor. They do not set the targets for Motor 01.

Station enforces a symmetric 2.95 V command limit, a 1 V/s ramp and
immediate zero on explicit zero setpoints. Both participants independently
enforce the narrower signed profile and a 3 V measured envelope. Sensors
settle after changes, so a software cutoff cannot guarantee an instantaneous
physical voltage. Failure ends the batch without voltage escalation.

During powered repositioning each role also checks each validated feeder
independently. Four consecutive RMS samples above 450 mA at Station or
300 mA at the far feeder, with less than 3 mm of camera progress in the
intended direction, end the session. A gap beyond 160 ms resets the series.
Only fresh frames already delivered at each reading count. High load with
little progress is a reason to inspect the car and track. It cannot diagnose
a stall. The driver cancels and the supervisor withdraws permission. The
shadow monitor, manual controls and E-stop latch are unchanged.

The existing conductor remains the sole PWM writer. Both participants
keep their independent 250 ms leases and the driver refreshes zero during
the pauses. On the first visibility transition the driver requests zero.
On return it does the same on first occlusion. Once zero duty is acknowledged,
one distinct clear report during the first 250 ms of the return stop can
delay evaluation while the car coasts. Both roles keep the target at zero.
The board must be hidden again before electrical rest begins. A second clear
report, a late one, or a contradiction before zero acknowledgment aborts.
The forward stop still aborts on any contradiction. Stable placement at
Station, a full camera dwell and both independent votes remain mandatory.
Uncommanded motion, command rejection, a bad stream, loss of ownership or
cancellation ends the session. Each motion budget is five seconds including the ramp.
Allow five seconds per stop to collect evidence. Each leg has its own
displacement bound, 205 mm forward and 120 mm reverse, checked on camera
observations. Sampling and coasting mean these are abort thresholds,
with additional stopping distance possible. Keep the area clear and contained.

Repositioning requires the camera recorder on MegaPegasus. It observes the native
Station view, encodes the BGR frames as JPEGs and emits timestamped measurements on
`/oasis/station/boxcar_motion`. Use a fixed pose, an unobstructed board
reference and a visually verified seed near the right edge of the yellow
side at row 307 in the rectified image. Use the actual pixel coordinate
for each run. The near face is 201 mm in front of the board. A ±10 mm offset error
changes the Live06 travel estimate by about ±13 mm. The 160 mm car length
is not the occlusion interval. Blue lighting, a hand, loss of the striped
panel, a frozen decoder or a viewpoint change can invalidate the estimate.

The two participants require the approved camera publisher, increasing
source time, differing consecutive fingerprints and observations younger than
250 ms. Each requires at least 24 frames spanning two seconds with at most
three pixels of spread after electrical settling within ±0.10 V. Neither
elapsed time nor measured voltage alone can start reverse. Separate rest
votes in the run directory bind to the current session, trial and leg.
Each side must still be healthy to continue. The trailing corner must stay in frame.
If observation fails, end the session. Inspect original frames before,
during and after each event, including any reported change of direction.
Keep the original measurements separate from subsequent camera replays.
Do not use the binary board signal to infer physical rest.

## Startup

Use the [clearance checklist](train-clear.md) for isolated maintenance.
Leave both feeders physically disconnected for policy installation and
removal. Verify free mode, no latch, no other writers and fresh zero
feedback. Keep the PS5 on Bluetooth at the desk with B and power
isolation available. Use identical reviewed code for the conductor and writers.
Use one fresh private directory on Station per session.

On MegaPegasus, source its normal workspace and start one bounded camera
recording before approval. Replace the path and seed with the current
calibration and starting edge. The recorder stops after 300 seconds.
Budget for the whole batch and the four-second telemetry tail before
approval. The recorder holds five seconds of pictures before READY.
Set CLIP to a fresh path, BOARD to a
fully visible board JPEG and SEED to the verified horizontal pixel.

```bash
source ~/Documents/oasis/ros-ws/oasis-lyrical/install/setup.bash
export PYTHONNOUSERSITE=1
export PYTHONPATH="$HOME/Documents/oasis/oasis_perception_py:/usr/lib/python3/dist-packages:$PYTHONPATH"
python3 -m oasis_perception.nodes.boxcar_video "$CLIP" \
    --reference "$BOARD" --seed "$SEED" --seconds 300
```

On Station with the normal train workflow, run the two roles in separate
shells using the same absolute approval path and mode. Start with
`MODE=disconnected` for isolated checks. Use `MODE=live` only for a
physically supervised powered session. In the staged validation overlay,
the equivalent command prefix was `python3 -m oasis_control.cli.train_cli`.

```bash
train supervise reposition --mode "$MODE" --approval "$RUN/approval"
train test reposition --mode "$MODE" --approval "$RUN/approval" \
    --motor 06 --wagon 'rebuilt reference boxcar'
```

The alias calls `train.sh` from the workflow checkout. In the tested
staging environment, start each shell on Station with the following
settings. Use the same RUN path in both terminals. Create it once with
`umask 077` and `mkdir "$RUN"`. Choose a new name for each experiment.

```bash
source ~/Documents/oasis/ros-ws/oasis-lyrical/install/setup.bash
source ~/.local/state/oasis/train-phase2c/clear01/install/local_setup.bash
export PYTHONPATH="$HOME/.local/state/oasis/train-phase2d/code:$PYTHONPATH"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export RUN="$HOME/.local/state/oasis/train-phase2d/$NEW_RUN"
export MODE=disconnected
export N=0
```

For a preapproved batch append `--auto-trials N` to **both** commands.
Use 1–5 for N. For ordinary operation omit the flag and use N=0 in the
file and policy. Each participant stands by for up to five minutes.
Pin the actual published driver and supervisor identities as in Phase 2C.
Supply these read-only parameters in the Station conductor startup file.

```yaml
/oasis/conductor_manager_telemetrix_station:
  ros__parameters:
    autonomy.enabled: true
    autonomy.driver_gid: "<verified driver GID>"
    autonomy.supervisor_gid: "<verified supervisor GID>"
    autonomy.max_voltage: 2.95
    autonomy.acceleration: 1.0
    autonomy.deceleration: 2.0
    autonomy.settle_seconds: 2.0
    autonomy.immediate_zero: true
    autonomy.batch_limit: 0
```

Save that file as `$RUN/policy.yaml` with the GIDs replaced. For example,
a five-trial batch uses `N=5`, `--auto-trials 5` on both roles and
`autonomy.batch_limit: 5`. The conductor enforces one session and a time
limit. Both participants enforce the count. This is a trusted graph.
The identity checks cannot protect against a malicious publisher.

On the staged Station the existing systemd unit reads `OASIS_ENV` and
`OASIS_TRACTION_POLICY`. Use this temporary override only on that unit
after verifying the physical isolation and zero-state checks above.
The passive configuration stays in place. Only the additional override
below is temporary. It survives service restarts until removal or reboot.

```bash
cat > "$RUN/setup.bash" <<'SHELL'
source "$HOME/Documents/oasis/ros-ws/oasis-lyrical/install/setup.bash"
source "$HOME/.local/state/oasis/train-phase2c/clear01/install/local_setup.bash"
export PYTHONPATH="$HOME/.local/state/oasis/train-phase2d/code:$PYTHONPATH"
SHELL
drop=/run/systemd/system/oasis_control.service.d/zzz-reposition.conf
test ! -e "$drop" || exit 1
printf '[Service]\nEnvironment="OASIS_ENV=%s/setup.bash"\nEnvironment="OASIS_TRACTION_POLICY=%s/policy.yaml"\n' \
  "$RUN" "$RUN" | sudo -n tee "$drop"
sudo -n systemctl daemon-reload
sudo -n systemctl restart oasis_control.service
ros2 topic info /oasis/station/traction_command --verbose
ros2 topic info /oasis/station/boxcar_motion --verbose
ros2 topic echo /oasis/station/traction_status --once
```

Verify the policy and fresh zero state first. Check the camera writer,
fresh motion frames and the two command publishers with `ros2 topic info
-v` on their exact topics. Confirm the board is obscured, the straight
is contained and clear, the car and rails are inspected, and the operator
has B and power isolation available. Coordinate any change to the physical
connections with the operator. The software cannot verify feeder isolation.

**The following action can start motion in preapproved mode.** Write the
approval only after all physical checks pass. Use full lowercase 16-byte
GIDs from Fast DDS on this trusted graph. The directory must be private
and shared locally by both processes. Never reuse an old approval.

```bash
umask 077
printf 'reposition %s %s %s %s %s\n' "$MODE" "$DRIVER" "$SUPERVISOR" "$N" "$CAMERA" > "$RUN/pending"
ln "$RUN/pending" "$RUN/approval"
```

For ordinary operation follow READY with a fresh physical A press and
release. Keep all controls neutral. Each leg stops at its first expected
board change. Removing the approval cancels the run. Use B if needed.
After both roles finish, verify zero output and actual rest, stop capture
with `touch "$CLIP/stop"` on MegaPegasus and preserve the native bag,
frame table, images and event logs. After confirmed physical isolation,
withdraw the temporary policy, restore the original passive environment
and verify zero, no writers, no lease and disabled autonomy.

Run these commands only after the roles have stopped and isolation,
neutral input, fresh zero and no E-stop have been confirmed.

```bash
mv "$RUN/approval" "$RUN/retired"
grep -F "$RUN/policy.yaml" "$drop" || exit 1
sudo -n rm -- "$drop"
sudo -n systemctl daemon-reload
sudo -n systemctl restart oasis_control.service
ros2 topic info /oasis/station/traction_command --verbose
ros2 topic echo /oasis/station/traction_status --once
```

## Regression

Run `oasis_control/integration/isolated_clear.py` with a built ROS workspace
and this checkout first on PYTHONPATH. It uses domain 187, localhost
discovery, private UUID prefixes and simulated motor objects. The hardware
runner never consumes replayed commands.


```bash
export PYTHONPATH="$PWD/oasis_control:$PWD/oasis_control/integration:$PYTHONPATH"
ROS_DOMAIN_ID=187 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_STATIC_PEERS='' \
  python3 oasis_control/integration/isolated_clear.py
~/.local/state/oasis/train-prune/20261213T021611Z/test-originals.sh
```

## Phase 2D baseline

The isolated ROS suite passed on the Mac and Station, including a
two-cycle batch. The disconnected hand test did not complete reverse.
The operator skipped further hand rolls. In three powered starts one car
movement of about 26 mm ended on a false edge jump. Two timed out with
idle-like feeder currents. There was no real board clearance or reverse
in this series. Do not infer uphill performance or positioning precision
from the simulated stops. See `~/train-data/reports/phase-2d/` on the Mac
for the native session IDs, timeline plots and footage. Resolve the
intermittent electrical load before progressing to unattended studies.


## Phase 2D.1 checks

After a manual move, inspect the actual right edge before seeding the
tracker. A seed near the middle of the body can lock onto a handle even
with a stable reading. Check the corner against the original image.
At startup with both feeders disconnected, verify zero PWM followed by
forward direction initialization, including after a previous reverse run.
Check polarity again from the measured trace. Do not assume a restart
resets the microcontroller direction.

The first Motor 01 return reached the board but failed its rest vote.
A later uphill attempt drew 534 mA at Station without resolved travel
before a camera timeout. Offline replay of the load check flags the
latter at 525 mA and leaves the moving return unflagged. The original
traces used the earlier profile. See `~/train-data/reports/phase-2d1/`
for the session IDs, synchronized video, comparison and current results.
