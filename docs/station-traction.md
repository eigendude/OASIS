# Station traction wiring and fault response

Installation record for Motors 01–09, 18 December 2026. An inventory entry
does not authorize motion.

## What connects to what

The owner confirmed one switching adapter, one bridge and two injections.
The same 12 V supply also powers Station, the Uno and the rest of the
LEGO model. The diagram shows the traction branch only.
The owner confirmed the three stacked LEGO electrical bricks and the
location of the voltage taps on 21 December 2026.

```text
12 V DC, 5 A, 60 W nameplate
  └─ DC barrel plug → terminal adapter → Pololu V+ / GND
       OUT A / OUT B (one switched pair)
         └─ Bottom brick → conditioned A3 and A4 taps → HUD Motor V
              └─ Middle brick → clips → meter 0 → clips → Station  ┐
                   └─ Top brick → clips → meter 1 → clips → far end ┘
                               same two continuous running rails
```

The H-bridge pair lands on the bottom brick. Both 1 µF measurement
paths start there. Station publishes the signed differential through
`traction_voltage`. Motor V excludes downstream voltage drops across
stack contacts, clips, meters and rails. The upper bricks take the
same switched pair through the stack. The meter branches are parallel.
The LEGO connectors are quick breakaways. The ACS37800 boards sit
between two runs of clips before the feeder connections.

### Feeder polarity

On 29 December 2026 the operator traced the controller and rail ends
of both meter leads. With the two large pads nearest the viewer and
the red LED at upper left, the [SparkFun PCB design](https://github.com/sparkfun/SparkFun_Qwiic_Power_Meter_ACS37800/blob/e61b9a3db69babaefc348e3197b1f4b8354bc63c/Hardware/Qwiic_Power_Meter-ACS37800.kicad_pcb)
places J8 (IP+) on the left and J9 (IP−) on the right.

| Board | PCA9548A channel | IP+ from controller | IP− to rail |
|---|---:|---|---|
| Station, left, power_meter_0 | 1 | Red | Yellow |
| Far, right, power_meter_1 | 6 | Red | Green |

Both boards read at 0x60 behind mux 0x70. Positive current enters red.
Both black leads return through the stack to the **other switched motor
output**. That leg can switch high in reverse. Never treat black as a
fixed ground reference. The lead trace establishes orientation. Check
electrical sign and gain with an independent reference.

The [default jumpers](https://docs.sparkfun.com/SparkFun_Qwiic_Power_Meter_ACS37800/hardware_overview/)
sense IP+ relative to board ground. The installed jumper states remain
unverified. The recorded reverse response is consistent with both red
nodes on the A4 side. A4 near ground can give low voltage and power
codes while A3 drives the motor. Use the conditioned A4 minus A3 for
the signed bridge differential. Neither feeder independently measures
motor terminal voltage or power.

### Supply and return paths

The owner confirmed this wiring on 20 December 2026 local time. The
external 5 V regulator powers the Pi and the other 5 V devices. The Uno
gets its 5 V from the Pi. The connections are soldered. There are no
solderless breadboards. All grounds connect, and the divider returns meet
at a common solder joint. Its location relative to Uno GND, other branch
points, return currents and potential differences remain unknown. Avoid
assuming that a shift at the regulator appears unchanged at the Uno.

A0 measures the 12 V supply through the repaired divider. The ACS712 on
A1 is unreliable. A2 is the working SparkFun IR reflectance sensor in the
helipad. The helicopter stayed parked during the recent electrical and
speed experiments. A white brick very close to the emitter and receiver
covers them. The landing animation is inactive in steady landed mode.
Keep the geometry fixed. Use A2 as a sensor observation only.

A3 and A4 are the conditioned blue and green rail taps. Each has 1 µF
plus 10 nF. Compare external channels and bandgap before inferring a
bridge change. A common input offset approximately cancels in the
difference of two responsive, closely matched taps. A tap pinned at zero
can conceal a negative change. Predicting a positive shift there requires
checking the observed low codes and the unknown starting margin below
the ADC floor. A2 alone cannot establish a rail correction.

### Uno reference history

The former lead from the external 5 V regulator to AREF was removed well
before the December experiments, possibly more than a year earlier. The
physical date is unknown. Firmware selected EXTERNAL in db58a6bba and
removed the call in bde5566eb on 19 July 2026. The current conductor rail
scan explicitly selects AVCC (REFS1:0 = 01). The internal bandgap is a
separate ADC input on mux 14. Leave AREF disconnected. The host converts
at a nominal 5 V. Bandgap ratios indicate relative AVCC only to the extent
that the bandgap voltage and converter offset remain stable.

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

### Routine LEGO feed connectors

Station stays up for routine handling of the intact, low-voltage LEGO
bricks. Garrett handles the plastic bodies and the mechanical fit. Keep
the common supply, logic, Uno descriptor, driver, terminals, clips and
instrumentation untouched. The bricks have no established load-break
rating. Never make or break a connection under drive or use a connector
as a stopping device.

1. Secure the stationary car. Keep B latched on the HUD, in Station
   status and on disk. Inhibit starts throughout. Require idle with no
   active or pending operation, lease, manual owner or automatic mode.
   Verify fresh neutral DualSense reports directly while stopped. A blank
   supervisor field is insufficient. Do not start a test, change
   direction, reset, replace services or queue a restart during handling.
2. Monitor fresh, advancing evidence before, during and after the change.
   Require zero demand, digital zero from the Uno D5 timer and port
   flags, both individual A3/A4 taps at zero in the same scans, normal
   FF1/FF2, valid meters and no alarms or faults. Check rest independently.
   An old compare count can remain at digital zero. Loss of evidence,
   motion or a changed latch stops the procedure. These checks establish
   the control state. They cannot certify the voltage at an open contact.
3. Identify the open bricks. Garrett assesses the accessible connectors
   and decides whether to restore them. Under his standing instruction,
   his act of seating both feeds is his acceptance of their condition.
   Notify him in Codex and monitor the transition. Do not ask for a
   confirmation phrase, a routine meter test or a shutdown. If he has
   already restored the pair, leave it in place for the checks below.
4. Garrett handles only intact bricks in their original orientation,
   one at a time under the same stop. Avoid disturbing clips and leads.
   Either injection can reach the other via the rails as soon as one is
   made. Monitor both. Stop for damage, exposed strands in the handling
   area, heat, a spark, unexpected motion or signs of actual backfeed.
5. Keep B latched. Check both raw and filtered channels over fresh paired
   scans after the three-read average has turned over. Require return to
   connected idle, stable zero and rest. A voltage change cannot prove
   both bricks are seated. Keep the operator's physical assessment and
   the observed transition together. Leave any conflict or missing
   evidence interlocked. Only the operator can resolve B. A fresh attended
   admission is required for motion. Never restart or retry automatically.

If asked to establish actual voltage at separated contacts, no installed
sensor can do so independently. Resolve unexplained voltage before
recommending reconnection. An independent DC and AC measurement across
each accessible pair would require a suitable working meter on voltage
inputs, safe access and consideration of bandwidth and other sources.
Do not probe awkward contacts, bridge poles, use a load as a test or
suggest a connection to diagnose voltage. If the operator has seated
the bricks independently, do not reopen them to reconstruct a past
reading. Treat a persistent connected discrepancy as a fault.

### Interpreting open feeder readings

The two stacked LEGO feed breaks are **before** the meter assemblies. With both
open, A3/A4 still sample the bottom brick. The separately powered
[ACS37800 channels](../oasis_drivers_cpp/ACS37800.md) remain on the
other side. With the driver reference removed, pickup or input bias can
affect their high-impedance voltage paths. Real backfeed must also be
considered. RMS has no polarity. Low indicated active power, zero
demand and clipped low tap codes cannot settle this question.

The separate insulated rail-end plugs are **after** the meters.
With both rail ends open and the stack intact, each IP− lead ends at
its own open plug. Under the traced wiring this removes sustained rail
load current while the IP+ voltage dividers and bridge remain connected.
Record operator evidence for both breaks. Connected idle and this
open-load condition can look alike. Neither verifies de-energization
or permits touching exposed contacts. Keep signed offset observations
separate from [validated calibration](../oasis_drivers_cpp/ACS37800.md#offline-calibration).

December 2026 raw idle means in V RMS, ordered Station / Far, illustrate
the distinction. The December 21 reference audit identifies B2 as
physical C and B5 as physical B.

| Configuration | Station | Far |
|---|---:|---:|
| Both feeds connected, A4 | 0.200 | 0.166 |
| Both LEGO inputs open, B2 | 7.709 | 7.753 |
| Both inputs connected, railway outputs open, B5 | 0.182 | 0.148 |
| Both feeds restored, D2 | 0.170 | 0.136 |
| December 27, both LEGO pairs reported open | 9.080 | 9.124 |
| December 27, operator restored both bricks | 0.178 | 0.145 |

The joint fall to connected idle, with B latched, neutral input, D5 and
both taps zero, corroborates the expected restoration. The feeds share
rails, so this signature alone cannot count seated bricks, identify an
operator or issue a command. It gives no retrospective contact-voltage
bound or calibration offset. Preserve the [drive limits](../oasis_control/oasis_control/train/drive_profile.py)
and [raw and filtered idle check](../oasis_control/oasis_control/train/experiment.py).
The 0.774597 V limit per channel is a motion protection. It is neither a
connector rating nor a substitute for independent measurement.

### Maintenance boundaries

* For ordinary warm software replacement use [descriptor retention](motor-pwm.md#station-software-replacement).
  Preserve independent inhibition. For an outage that removes software
  protection, verify both feed breaks beforehand and maintain them through
  restoration. No firmware or reset. Do not handle plugs during a switch.
* For cold USB recovery, firmware work or electrical bench testing with
  logic power only, stop, secure the train, switch off and disconnect the adapter
  from its source. Separate the **common DC barrel** and disconnect **all**
  traction LEGO pairs under no load. Secure against reconnection. Verify
  discharge with a suitable independent meter at V+, across the outputs
  and rails at both ends, and each conductor relative to return. Check
  for alternate paths via USB, instrumentation, auxiliaries or another
  connection. Verify again if the configuration changes. Restore only the
  logic power required for that test while traction remains separated.
* For work on the supply, barrel, wiring, terminals, clips, driver,
  divider, meter, rails or other circuitry, isolate the affected supply
  and auxiliary power. Isolate both ends of the section under test. A disconnected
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
| Controller takeover, stale pad or B | Manual reports expire at 250 ms. A delivered B latches stop. Persistence across replacement needs a configured stop file. | Wireless, DDS, host, serial and output can fail. Exercise neutral, claim, release, lost reports and B on the protected load. Preserve a real stop. No independent energy break. |
| Conductor or writer disappears | [Bridge](motor-pwm.md) requires a live writer, fresh zero and advancing source times, rejects positive commands aged 100 ms and disarms at a 250 ms gap. | Verify rejection and rearm. A host write cannot confirm applied PWM. |
| Bridge lost or parser stuck | [Uno watchdog](../oasis_mcu/src/telemetrix/profiles/conductor/motor_pwm_watchdog.cpp) uses Timer0 compare B, 250 ms from accepted frame start. It forces OC0B low even waiting for a byte and inhibits a late tail until fresh zero. Historical flash comparison and simavr support this path. | Stop renewals under protected load. Time from loss through the last possible queued write to sustained inactive output. This timer depends on working AVR interrupts, clock, pin and bridge. |
| Cold open, DTR reset, brownout | Default bias, archived bootloader and inactive firmware startup support expected low. Warm replacement avoids reopening the port. | Verify cold behavior under inhibition only if needed. Bias cannot stop a shorted output. |
| Driver faults | Per Pololu, FF1/FF2 low/low is normal, low/high detected short disables and latches, high/low temperature indication does **not** disable, high/high undervoltage disables temporarily. RESET low clears the latch. Station counts reported rising edges. | Verify flag mapping without inducing a short. Counters can miss brief faults and reset with processes. No general motor overcurrent or thermal trip. Prevent reactivation on supply recovery. |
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

The installed controller uses B (🚫 when latched) and the Uno watchdog.
No run mode assumes a separate traction switch or a timed human response.
The measured command-loss interval applies while the control hardware
can still stop drive. It cannot bound a stuck output stage. Switching off
the shared adapter also removes power from Station and the Uno. Use
[the routine procedure](#routine-lego-feed-connectors) for intact LEGO
bricks with traction disabled. Keep full isolation for electrical work.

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

These are nominal component predictions. The measured mean is 5.96 ms. The four rise/fall estimates are
5.77/5.64 ms forward and 6.28/6.15 ms reverse. Retain explicitly logged
poles on replay and the 73.53 ms fallback for journals without this field.
See the [unloaded results](#unloaded-bursts) for response and ripple.
A full-scale step can still take about 35 ms to cross a few ADC codes.
Recheck variation under load before changing the protection bands.

Station uses the same-scan signed difference
(A4 minus A3 after scaling), gain 0.9825 and
a ±0.05 V telemetry zero band. Trace the taps first. They measure one
pair of points only. The independent feeder channels are mux 1 and 6,
both 0x60, on the Pi. A0 clipping doesn't by itself erase these data.
Check common ground/reference integrity and loaded gain before relying on
them. A1's ACS712 tap lacks calibration.

1. With power removed map terminals, polarities and contacts. Use a known
   protected load at one injection and then the other. Change the test load and test wiring
   only with the affected circuits de-energized. Compare each branch
   alone and both together. Confirm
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

No permanent external waveform reader is assumed.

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

### Paired voltage scans

The conductor profile uses the Uno ADC in free-running mode for A3 and
A4 when both inputs report continuously with zero differential threshold.
It keeps AVCC as the reference. The first group samples the internal
bandgap as an input and retains the last code for drift checks. No absolute
gain correction follows from its nominal voltage. Each subsequent tap
discards one conversion after the mux change and sums ten 10-bit codes.
At 16 MHz with a prescaler of 128, the 104 µs spacing walks through
one 1,024 µs PWM period in 1,040 µs. The ISR stops after each group and
the foreground can keep parsing commands. No PWM timer changes are needed.
See the [ATmega328P ADC timing and multiplexer tables](https://ww1.microchip.com/downloads/en/DeviceDoc/ATmega48A-PA-88A-PA-168A-PA-328-P-DS-DS40002061A.pdf#page=249).

A duty change, D4 write, inhibit or timeout invalidates an in-flight
pair. Renewing the same count retains it. The sampling window does not
remove analog settling after a change. Overlong conversions and missing
space in the UART queue discard the batch. Output clipping remains a
full-scale reading even if only one conversion clipped. The existing
reader alarms on a full-scale rail. A0, A1 and A2 remain single readings.

Report 26 retains the pin count and three-byte reading triples. After
them comes a big-endian extension (32 bytes for 0xA1 or 39 for 0xA2). The two ordinary
tap values are rounded means. The updated reader cross-checks these
against the sums, rejects invalid extensions and uses fractional codes.

| Bytes | Meaning |
| --- | --- |
| 0–1 | Version 0xA1 or 0xA2 and ten retained samples per tap |
| 2–5 | A3 group start in wrapping Uno microseconds |
| 6–9 | A4 start offset and elapsed time to framing, each in µs |
| 10–13 | Bandgap code and output snapshot |
| 14–21, 22–29 | Sum, minimum, maximum and conversion group span in µs for A3 and A4 |
| 30–31 | TCCR0A and OCR0B |
| 32 | 0xA2 only, typical ADC absolute accuracy in LSB |
| 33–35, 36–38 | 0xA2 only, unsigned sums of squared codes for A3 and A4 |

The snapshot high byte packs direction and endpoint PORTD bits 4 and 5,
compare interrupt enabled in bit 6, PWM connected in bit 3 and Timer0
waveform bits 0–1. The low byte is OCR0B, meaningful for active PWM only.
A raw high or low endpoint must be interpreted with these flags.

The bridge estimates the paired aperture midpoint from the elapsed
time, start separation, sample aperture and 8N1 wire duration. It uses
the earliest compatible recent arrival within a one-second window to
limit the effect of host backlog. The shared batch header is an estimate.
USB delay, oscillator drift, preemption and sequential tap skew remain.
Retain DDS source and arrival separately for synchronization. The optional
Station topic `/oasis/rail_scan` carries a UInt32MultiArray in this order.

| Index | Value |
| --- | --- |
| 0–3 | Header and bridge receipt, each Unix seconds then residual µs |
| 4–7 | Uno start, separation, elapsed µs and retained count |
| 8–10 | Reference code, output snapshot and packed timer registers |
| 11–14, 15–18 | A3 and A4 sum, minimum, maximum and span µs |
| 19–21 | 0xA2 only, typical LSB, A3 sum of squares, A4 sum of squares |

#### Uno measurement uncertainty

With Station snapshots enabled, the conductor publishes
[`/oasis/rail_uncertainty`](../oasis_msgs/msg/RailUncertainty.msg) at sensor
QoS for each matched pair. Join by the original analog header stamp. A missing quantity is NaN on ROS and null in JSON. An old
record without uncertainty stays unknown on replay.

* The [ATmega328P ADC table](https://docs.arduino.cc/resources/datasheets/Atmel-42735-8-bit-AVR-Microcontroller-ATmega328-328P_Datasheet.pdf#page=374)
  lists 2 LSB typical total absolute error at 4 V and 200 kHz. Station
  uses nominal 5 V and 125 kHz. Treat that number as a comparison scale.
  It provides neither a standard deviation nor a guaranteed bound.
  Quantization is already included. Convert each code using the same
  nominal reference, 1023 denominator, divider and gain as its reading.
  Add magnitudes for the differential. No averaging credit applies to
  shared errors. AVCC drift, divider and gain residuals, the zero deadband
  and sequential timing remain outside that scale.
* For sum S and sum of squares Q the observed population SD is
  `sqrt(10 Q - S²) / 10` codes. PWM ripple can be correlated. Report both
  tap SDs and their sum as a ceiling on differential SD for unknown
  covariance. Keep the sum of the largest absolute deviations from each
  tap mean separately. Neither quantity estimates the error of the mean.
  Flag any zero code because the lower tail can clip. Full-scale rail
  clipping still trips the alarm. A0 has one code per report. The stream
  SDs describe variation between reports, including real voltage changes.
* The traction proxy uses the current sum available to the voltage
  callback. Multiply the voltage contributions by that same sum for watts.
  The two ACS37800 feeder currents and measured active powers have separate
  error sources. None of the Uno terms changes a controller limit.

Install the message, control and bridge updates before changing firmware.
An old reader rejects the longer frames. With 0xA1, `firmware_reported`
is false, the host supplies the datasheet scale and the measured extrema
remain usable. Within-scan SDs stay unknown until 0xA2. Five pins now take
57 bytes, adding about 608 µs at 115200 baud. Verify both receipt orders,
matched header stamps, the actual report rate and watchdog behavior.

### Production rate and repeatability

The December 19 UTC comparison is in the Train catalog under
`studies/station-electrical-h-bridge/20261219T054146Z/`.
Station reports the five channels every 40 ms. The original 0xA1 reports
used 50 bytes at 25 Hz, or 10.85% of the 115200 baud return link. The
0xA2 reports use 12.37% at the same cadence. The 20 ms trial
doubled this cost. The 100 ms trial lost the recorder's freshness margin.
At idle under camera, recording, compiler and storage load, 1,057 installed
reports gave 25.04 Hz, with a maximum publication gap of 65.6 ms.

With the same count and previous duty, within-step RMS scatter fell from
41.7 to 7.0 mV. Comparing each steady sample to the older diagnostic burst
gave 100.0 and 61.2 mV RMS respectively. The separate 25 and 50 Hz trials
agreed to 5.5 mV RMS in their visit means. These statistics answer
different questions and cannot establish absolute voltage accuracy.

The old 77.75 mV forward offset existed before calibration. Across 12 low
settings randomized above-minus-below approaches gave 3.0 mV on average
with a count-level 95% interval of −10.3 to 16.4 mV. A separate repeat
with matched previous counts changed by 37 mV on A3. Treat segment drift
as a source of uncertainty. A coefficient proportional to off-time helped
describe one between-run shift but has no established causal calibration.
Keep a fixed reference in subsequent motor sessions. No unloaded result
qualifies loaded traction, route distance or motor heating.
