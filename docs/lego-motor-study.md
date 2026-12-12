# LEGO motor study

Test only one powered motor on the rails at a time. Remove or electrically
isolate all other motors. Use the same boxcar, orientation, load, track,
starting position, and clean rail conditions for every motor.

The motor study is never launched automatically. Install the updated
`oasis_control` package and restart the station conductor before attempting
active driving. Keep a gamepad available for the B-button emergency stop.

Start with an observer run to check the detector and meters:

```sh
ros2 run oasis_control motor_study --ros-args -r __ns:=/oasis/station \
  -p motor_id:=motor_01 -p drive:=false -p passes:=5
```

Manually drive the car with the controller in a single direction. Verify the
camera sees the checkerboard when clear and loses it only when the boxcar
passes. Check that both power meters provide STATUS_OK readings and the
conductor reports a plausible motor voltage.

For the first autonomous run, place the isolated motor and boxcar on the
track, release the gamepad, make sure the checkerboard is clear, and choose a
conservative setpoint:

```sh
ros2 run oasis_control motor_study --ros-args -r __ns:=/oasis/station \
  -p motor_id:=motor_01 -p drive:=true -p target_voltage:=3.0 -p passes:=5
```

One signed voltage target (V) per invocation; negative means reverse. The
station's nominal 7.30 V limit applies, with no boost. The target is a calibrated
PWM command, not a closed-loop voltage setpoint. Only the conductor writes PWM.
An explicit arm is required; the lease expires in 250 ms without fresh commands.
Gamepad activity, emergency stop, telemetry loss, a driver-fault counter change,
an overcurrent indication, or the run/passage timeout aborts the run. A new
invocation is needed to start again. The existing MCU PWM watchdog is unchanged.
Keep physical supervision; the software is not a hardware safety interlock.

Results are written to an exclusive CSV (set `output_csv` to choose a new
path) and published as JSON strings on
`/oasis/station/motor_study_result`. Each row contains confirmed detector
edges, occlusion time, interval between entry edges, voltage and duty, valid
current samples from both ACS37800 meters, and sample counts. The legacy
ConductorState.motor_current is not used because it is still an ADC voltage.
The traction-power column follows the conductor's estimate: absolute measured
motor voltage multiplied by the summed meter current. It is not motor shaft
power. Verify meter wiring/calibration before interpreting current and power.
Missing telemetry within a passage is blank/null, not zero.

The default body length is 20 studs (160 mm), recorded as metadata. A full
checkerboard detector measures loss of detection over a region, not passage
through a point. Its Bool messages have no capture timestamp: DDS publication
time includes variable detection delay, and detection failures also produce
false. A 2-frame confirmation suppresses isolated glitches but cannot prove
that a train caused a persistent occlusion. Do not convert the 160 mm body
length directly to speed.

For absolute speed, measure the closed track loop in metres and set
`loop_length_m`; mean lap speed is loop length divided by time between
successive entry edges. Alternatively calibrate the effective occlusion
distance (including the detection region and perspective) and set
`effective_gate_length_m`. Both default to zero (speed is unavailable).
Use only a single-direction run; reverse runs must be separate invocations.
A stamped, narrow virtual gate is a future accuracy improvement.

Compare motor IDs at the same measured voltage and load, using multiple laps
at each setpoint. Start at low voltage and only increase after confirming
normal movement. Suggested initial setpoints: 3, 4, 5, 6 and 7 V in each
direction. The configurable `max_current_a` is disabled by default because a
motor-specific safe current has not been established. Set it once calibrated.
Power meter freshness is required by default; disable only deliberately with
`require_power_meters:=false`. Passage timeout defaults to 30 s, total run to
120 s; adjust for the measured loop at low speeds.
