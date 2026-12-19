# Station traction wiring and fault response

Installation record for Motors 01–09, 18 December 2026. See the
[qualification records](motor01-commissioning.md#evidence-and-reservations)
and [release measurements](train-lab-validation.md). An inventory entry
does not authorize motion.

## What connects to what

The owner confirmed one switching adapter, one bridge and two injections.
The branches below are electrical paths. Their exact junction and the
locations of the voltage taps still need tracing.

```text
12 V DC, 5 A, 60 W nameplate
  └─ DC barrel plug → terminal adapter → Pololu V+ / GND
                                     OUT A / OUT B (one switched pair)
                                        ├─ LEGO → clips → meter 0 → Station  ┐
                                        └─ LEGO → clips → meter 1 → far end  ┘
                                             same two continuous running rails
```

[Inventory](media/station-traction/inventory.json) and
[SHA-256](media/station-traction/SHA256SUMS) cover the original files
from Downloads. Station retains the original photos and pre-repair inventory under
`~/.local/state/oasis/motor01-commission/lab25/wiring`. The revised inventory
is in `~/.local/state/oasis/train-rc`. The installed
`equipment.json` keeps this information under `installation`, separate
from measurements, references for qualification and expiry.

| Unmodified photograph | Visible evidence | Still unresolved |
|---|---|---|
| [Station](media/station-traction/PXL_20261219_011210393.jpg) | Grid, yellow car, Uno, instrument boards, wiring and pad | Motor identity, route clearance, current operating state |
| [Supply](media/station-traction/PXL_20261219_011433154.jpg) | Switching adapter marked 12 V DC and 5 A. Their product is 60 W. | Actual voltage, regulation, fault response, permissible motor current |
| [Connection](media/station-traction/PXL_20261219_011404147.jpg) | Mated barrel and terminal adapter | Polarity at the driver, drop and live isolation |
| [Contacts](media/station-traction/PXL_20261219_011256303.jpg) | Removable blocks, clips and **exposed strands beside the upper red clip** | Inspect isolated before energizing. Check both sets for loose strands, shorts, jaw grip, insulation and strain relief. Reterminate as needed. |
| [Driver](media/station-traction/PXL_20261219_011228818.jpg) | PCB, screw terminals and large axial capacitor | Exact part marking, capacitance, discharge time, fault wiring and any independent interrupt |

### Maintenance boundaries

* For ordinary warm software replacement use [descriptor retention](motor-pwm.md#station-software-replacement).
  Keep the existing isolation state. No plug handling, firmware or reset.
* For cold USB recovery, firmware verification or testing the logic without
  traction, stop, secure the train, switch off and disconnect the adapter
  from its source. Separate the **common DC barrel** and disconnect **all**
  traction LEGO pairs under no load. Secure against reconnection. Verify
  discharge with a suitable independent meter at V+, across the outputs
  and rails at both ends, and each conductor relative to return. Check
  for alternate paths via USB, instrumentation, auxiliaries or another
  connection. Verify again if the configuration changes. Restore only the
  logic power required for that test while traction remains separated.
* For clip, divider, meter, rail or board work remove affected auxiliary
  power too. Isolate both ends of the section under test. A disconnected
  branch can be live from the other injection through the rails. A rolling
  motor can generate voltage. Account for stored charge and prevent motion.
  Verify absence of energy before contact and never use resistance mode
  on a live circuit. Neither connector has an established load-break rating.

The [energy isolation principles](https://www.osha.gov/laws-regs/regulations/standardnumber/1910/1910.147)
of controlling stored energy and verifying separation apply to the procedure.
Manual disconnection is available. It cannot trip unattended.

## Failure modes and existing coverage

[StationManager](../oasis_control/oasis_control/lego_models/station_manager.py)
identifies md07a, [Pololu High-Power Motor Driver 18v15 #755](https://www.pololu.com/product/755).
Use the original board's truth table. Its specified PWM default is low.
The [Uno R3](https://store.arduino.cc/products/arduino-uno-rev3) controls
DIR on D4 (low forward) and PWM on D5. The board photograph is consistent
with this record. Check the physical identification and continuity during
the isolated inspection. FF1/FF2 are configured on D8/D7.

| Event | Expected response and evidence | Gap and minimum verification |
|---|---|---|
| Normal zero or direction change | With a healthy powered bridge, PWM low drives both outputs low regardless of DIR, giving electrical braking. Firmware inhibits a direction write under drive until zero. | Verify sign, loaded decay and stopping distance. Zero differential can also mean both leads high or open. |
| Controller takeover, stale pad or B | Deliberate manual claim displaces automation. Manual reports expire at 250 ms. A delivered B latches stop across service replacement. | Wireless, DDS, host, serial and output can fail. Exercise neutral, claim, release, lost reports and B on the protected load. Preserve a real stop. No independent energy break. |
| Conductor or writer disappears | [Bridge](motor-pwm.md) requires a live writer, fresh zero and advancing source times, rejects positive commands aged 100 ms and disarms at a 250 ms gap. | Verify rejection and rearm. A host write cannot confirm applied PWM. |
| Bridge lost or parser stuck | [Uno watchdog](../oasis_mcu/src/telemetrix/profiles/conductor/motor_pwm_watchdog.cpp) uses Timer0 compare B, 250 ms from accepted frame start. It forces OC0B low even waiting for a byte and inhibits a late tail until fresh zero. Historical flash comparison and simavr support this path. | Stop renewals under protected load. Time from loss through the last possible queued write to sustained inactive output. This timer depends on working AVR interrupts, clock, pin and bridge. |
| Cold open, DTR reset, brownout | Default bias, archived bootloader and inactive firmware startup support expected low. Warm replacement avoids reopening the port. | Verify cold behavior under inhibition only if needed. Bias cannot stop a shorted output. |
| Driver faults | Per Pololu, FF1/FF2 low/low is normal, low/high detected short disables and latches, high/low temperature indication does **not** disable, high/high undervoltage disables temporarily. RESET low clears the latch. Station counts reported rising edges and inhibits the experiment. | Verify flag mapping without inducing a short. Counters can miss brief faults and reset with processes. No general motor overcurrent or thermal trip. Prevent reactivation on supply recovery. |
| Stall, poor contact, feeder outage | Both time-matched [ACS37800](https://www.allegromicro.com/en/products/sense/current-sensor-ics/integrated-current-sensors/acs37800) RMS channels, alarms, voltage and witnessed progress constrain software. A single feed can carry the load. | Calibrate separately. A jam can resemble normal loading. Require a safe worst blind interval or independent detection and interruption sooner. A fuse alone cannot resolve this. |
| Stuck PWM, failed FET, continuing erroneous demand or loss of shutdown logic | Neither B, FF, a software current threshold nor the Uno timer can always remove energy. No verified independent automatic trip in the inventory. | Prove a common interrupt under load including loss of its enable, supply return, measured decay and worst coast. Bound normal-current runaway as well as overcurrent. |

### Minimum common protection

A single working interruption upstream of the split can remove both
feeds. Verify that it still works with stuck PWM or a failed bridge,
including plausible current, the longest capacitor discharge, regeneration
and any auxiliary supply path. With a bounded load check residual drive
at both ends and confirm no unexpected restart on restoration. Compare
normal braking with the longer possible coast after removal. Either branch
can take the full load. Check the weakest wire, contact and meter. Supply
current during PWM can understate motor current during recirculation.

For an attended timed check, a reachable independent common source
control would need a measured bound including recognition, action and
decay. For unattended running the existing protection would have to act
automatically in time. The owner reports B within reach and no independent
switched outlet within reach. The contacts support de-energized separation.
Neither that procedure nor a delivered B proves either interruption bound.
No second device at the far end follows from the wiring.

## Supply investigation

A0 uses 26.62 kΩ from VIN and 9.83 kΩ to ground. The ideal tap ratio is
9.83 / 36.45 = 0.26968. At **nominal** 12 V expect 3.236 V or about
662/1023 with an assumed 5 V reference. The historical 12.18 V DMM
calibration applied gain 0.9781 to the reconstructed input. Inverting that
fit at 12 V predicts about 677 counts. Neither predicts saturation.
At 1023 the old display simply computed 5 × 36.45 / 9.83 × 0.9781 =
18.134 V. The nominal reference in Telemetrix is not a Vcc measurement.
v25 preserves raw scans, publishes invalid supply and spread as NaN at
full scale and restarts the estimator on a usable sample.

On 18 December the owner reported an unsoldered A0 resistor, then
reported repairing the 12 V circuit. Earlier records implicate R2.
All 2,311 independent A0 reports in `lab26/pad.jsonl` were full scale.
At 19:35 PST after repair with both feeders reported disconnected,
50 scans gave 677–689 counts, median 682. The existing conversion gave
12.001–12.214 V, median 12.089 V. The live Train HUD **Station** row
showed 12.0–12.2 V in 25 checks. **Motor** read 0.0 V throughout.
These are ADC estimates. Check VIN, reference and gain independently
before using them for loaded limits. This check did not measure Vcc.

Opening both LEGO connections leaves the divider upstream
of the disconnection if it is wired to VIN. An open return can pull
the tap toward VIN and endanger the input. For diagnosis, remove power
and verify continuity to Uno ground, R1, R2, junction and channel. Check VIN and
polarity separately with a meter. With the ADC isolated verify divider
output against a safe bounded source and measured reference **before**
reconnecting. Compare VIN, tap, reference and raw code together under
load. Distinguish an open return, incorrect resistor, channel mix-up,
reference error and real overvoltage. Repair or safely isolate a faulty
tap. A separate calibrated VIN measurement can qualify supply without A0
provided required monitoring and protection still work.

### Where the volts go

The owner replaced both 10 µF track capacitors with 1 µF on 18 December.
The owner confirmed that both parallel 10 nF parts remain. For a low-impedance driven step,
`τ = (R1 × R2 / (R1 + R2) + 1 kΩ) × 1.010 µF`. Each channel has its own
filter. Neither affects the A0 supply scale.

| Tap | R1 / R2 (kΩ) | Effective R (kΩ) | Nominal τ | Cutoff |
|---|---|---|---|---|
| A3 blue | 17.80 / 9.84 | 7.337 | 7.410 ms | 21.48 Hz |
| A4 green | 17.78 / 9.89 | 7.355 | 7.429 ms | 21.42 Hz |

The [simulation](../oasis_control/oasis_control/train/simulate.py) uses
their 7.419 ms mean. The old mean was 73.53 ms. Both inputs should settle
within 1% by 34.3 ms for an ideal step. See the [unloaded results](#unloaded-bursts) for measured response and ripple. Recheck loaded variation
before reusing voltage bands from the original filters. Ordinary 10 Hz
scans cannot resolve a 7 ms step. Keep the evidence window independent.

Station uses the same-scan signed difference
(A4 minus A3 after scaling), gain 0.9825 and
a ±0.05 V telemetry zero band. Trace the taps first. They measure one
pair of points only. The independent feeder channels are mux 1 and 6,
both 0x60, on the Pi. A0 clipping doesn't by itself erase these data.
Check common ground/reference integrity and loaded gain before relying on
them. A1's ACS712 tap lacks calibration.

1. With power removed map terminals, polarities and contacts. Use a known
   protected load at one injection and then the other. Change connections
   only de-energized. Compare each branch alone and both together. Confirm
   channel assignment, idle offset, load scale and sign. Trace any shared
   returns. A near-zero unloaded drop says little about a joint.
2. Measure across the **pair** at the H-bridge, after the LEGO and clips,
   across the meter path, at each injection and on the rails near the
   wheels. Compare like-for-like simultaneous readings under stable load.
   Use floating differential instruments suitable for PWM. Never common
   a grounded probe to a switching output. Resolve narrow dropouts with
   temporary isolated capture if the slow readings disagree.
3. Measure across each suspect contact, wire, meter and rail joint under
   the same load, including the return. Estimate resistance from matched
   drop and branch current under steady DC or matched waveform samples.
   Do not divide filtered differential voltage by summed RMS. Track load
   sharing and intermittent changes against chainage, both currents,
   camera and audio. Local rail loss with normal injections points to a
   rail joint. Normal wheel-side rail with a simultaneous drop behind
   the pickup implicates pickup contact. Without that last measurement
   retain pickup loss as a hypothesis. A stall or low RMS alone cannot
   locate it.

Use the [one commissioning session](motor01-commissioning.md#short-commissioning-sequence)
for these checks. No permanent external waveform reader is assumed.

### Unloaded bursts

On 18 December 2026 the operator reported both LEGO feeders disconnected.
With them open, reverse PWM excited A3 blue and forward excited A4 green.
The other channel stayed at zero in the corresponding ordinary scans.
This supports driver-side sensing. Exact terminal placement and physical
isolation still require inspection. Repaired A0 gave 669–689 counts over
4,998 scans, 12.077 ± 0.059 V (mean ± SD with historical gain).

The [bench image](../oasis_mcu/test/README.md#unloaded-voltage-burst)
recorded 26 pulses at D5 counts 20, 38, 46 and 59. Each rise and fall
has 52 MCU-timed samples at about 1.13 kHz. The fits account for phase
ripple on rises and floor clipping on both edges. At count 20 the decay
has few positive samples. For counts 38–59 the mean effective time
constants and 95% repeatability intervals were

| Tap | Rise (ms) | Fall (ms) | Nominal (ms) |
|---|---|---|---|
| A3 | 6.45 (6.12–6.78) | 6.22 (5.96–6.49) | 7.410 |
| A4 | 5.84 (5.74–5.93) | 5.68 (5.48–5.88) | 7.429 |

The data support a much faster filter. They cannot identify the individual
capacitors. At count 46 the observed spans were 0.337 and 0.390 V,
well above the 0.067 V minimum voltage shift for a step. PWM phase can
move readings outside the loaded band. The inactive and settled zero
samples stayed at code zero. A zero code can hide negative offset.
One delayed zero coincided with stale feedback. Keep the 294.12 ms
observation window and loaded thresholds separate from the RC model.
Retain the 73.53 ms fallback for older journals.

See the Mac dataset under
`~/Datasets/Train/studies/station-electrical-h-bridge/20261219T041240Z/`.
The full original flash image and 100 ms scans were restored.

### Full unloaded range

The second disconnected study on 18 December 2026 covered all 256 counts
ascending and descending with each polarity, including bounded constant
HIGH. See the standalone report and raw evidence on the Mac under
`~/Datasets/Train/studies/station-electrical-h-bridge/20261219T045935Z/`.
Timing aborts split the passes into segments. Each resumed at verified
zero and approached the next count from its neighbor.

The [Arduino AVR core](https://github.com/arduino/ArduinoCore-avr/blob/master/cores/arduino/wiring_analog.c)
drives D5 digitally at 0 and 255. OCR0B can retain a different count.
Use COM0B, PORTD5 and the interrupt mask together. Timer0 ran in fast PWM
with TOP 255, so counts 1–254 gave nominal fractions (count + 1)/256.
The bridge truncates a Float32 times 1023. Sending count/1023 directly
loses a count in 135 bins. The temporary local diagnostic used zero or
(count + 0.5)/1023. The [fixture](../oasis_mcu/test/README.md) exercises
withdrawal and expiry at the endpoints.

The two-approach estimates at 255 were +12.122 and −12.226 V against
12.070 V average A0. Historical divider gains limit absolute accuracy.
The first counts above 50 mV on both approaches were 10 forward and 9
reverse. Maximum observed sweep ripple was 645 mV peak-to-peak at 122
forward. Opposite-approach RMS disagreement fell from 125 mV for a single
sample to 35 mV for 16 consecutive readings over 10.6 ms. Integration in
PWM phase took 22.0 ms and gave 32 mV. Preserve the independent raw
shutdown observations when experimenting with averages.

Frame 358 followed a stale controller report. Zero took 189 ms from
publication to serial completion, including 166 ms before the bridge
callback. The first ordinary reported zero was 633 ms after publication.
The Uno already read zero in the first conversion after the zero write.
The physical cutoff instant and any earlier watchdog action are unknown.
Keep the 8.45 V ordinary cap, loaded calibration and protection deadlines.
