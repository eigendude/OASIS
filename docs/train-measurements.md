# Measurement handoff

Use `oasis_control.measurement` offline. It has no ROS, actuator or mission
dependency. The input contracts are observations. No function authorizes
movement, assigns a recovery or declares a physical failure.

- `replay.records` reads samples.jsonl in callback order. Pass an
  independently saved SHA-256 to check the export. For closed original
  SQLite bags, `verify_receipts(samples, bag)` compares the entire sequence
  against topic, storage time and the adjacent CDR receipt (publisher,
  sequence, DDS source and arrival). It does not deserialize message
  payloads. It rejects a nonempty WAL and never opens the bag for writing.
- `timing.Delivery` keeps capture, publication, DDS and callback clocks
  distinct. Signed differences preserve clock skew. Missing stamps stay
  unknown. Use image exposure time for motion and the original source
  time for legacy observations without headers.
- Parse each Station ACS37800 power_meter_0 and far power_meter_1 message
  as `PowerMeterV3` with `electrical.Meter.parse`. Retain the complete
  [wire evidence](station-measurements.md#version-3). Match epoch, scan
  sequence and filter kind. Record rejected rows and overcurrent
  indications independently. `paired` matches identical header stamps
  across uneven batches and excludes duplicate keys. Compare input and
  output counts. The two windowed RMS magnitudes give a relative share,
  never a combined RMS measurement. Use measured idle bands per setup.
  Reverse active power can approach zero under load.
- `fingerprint` bins median loaded share by time between independent
  landmarks. `similarity` returns common coverage and correlation. Keep
  missing bins empty. Compare different complete passes under matched
  conditions. Similarity cannot establish position or motion.
- `tap_volts` excludes saturated normalized values, including A0. Use the
  existing StationManager divider calibration for rail voltage. The
  [1 µF filters](station-traction.md#where-the-volts-go) give nominal
  time constants of 7.41 and 7.43 ms. Historical 10 µF captures and
  pre-change simulation journals use about 73.53 ms. Electrical
  settling cannot establish wheel rest. `center_mv` and `bridge_count`
  model the published float and
  truncation to D5. They predict a request, never an observed write.
- `passages.PassageDetector` records first evidence and confirmation
  separately. Pass None for invalid visibility. Mark an unknown crossing
  with None in `intervals`. Supply the actual same-direction edge and
  control for changes of setting independently. Binary occlusion alone
  cannot establish a lap.
- `timing.breakaway` returns ns from first applied duty to the first
  displacement above the measured noise floor with continued progress.
  Supply the last stationary sample before duty. `coast` separates
  post-zero travel from command latency. Supply a calibrated monotone
  bracket and an independently verified final rest. In L29 the historical
  rear moved about 133–134 px after the decision. Only 49.5 px was
  attributed to post-zero coast, interpolated within 35–69 px. Keep those
  pixel quantities separate from calibrated mm.

For camera-only motion, use [train kinematics](train-kinematics.md).
Complete that reconstruction before joining any command, feeder or
microphone sample. Keep local stripe crossings separate from surveyed
axle observations and operational predictions.

## Physical evidence and scope

Eleven retained December 13 Motor 06 exports (including trimmed sessions)
matched 140,914 bag receipts in order. They gave 5,621 unique feeder
pairs, 5,629 unusable A0 readings and 48 complete legacy occlusions with
two-observation confirmation. These counts describe the retained subset.
The original twelve-session review at 01ffa0db covered longer recordings.

In b8a6b7fd the operator reported a derailment around +7.215 V. Far current
fell from 238 to 111 mA and recovered. In 0d3a7da3 the operator reported a
**3 foot failure** around +8.370 V. Far current fell from 208 to 90 mA,
rebounded to 364 mA and later approached idle. The approximately 600 ms
between electrical changes gives no measured warning lead before rollover.
Separate pre-impact and rebuilt consists. Compare loaded stationary
examples such as L09 with low-load examples L22 and L23 using exposure,
duty, both meters and audio together. Keep labels independent of detector
outputs.

## Historical references

The historical pairing implementations at a2ff8c08 and 961b68c9 informed
the offline join. The forward filter at 54b0ed11 assumes a particular
cruise range, observation cadence and elapsed time. Reassess those
assumptions before reusing it. See 04c71eb8 for the original passage
exports, e783837f and 7356dbdf for anomaly evidence, and 07edf3a8 and
9b93463e for deferred recording work. Keep analysis off any future
control path. See [checkerboards](checkerboard.md), [boxcar](boxcar.md),
[microphone](microphone.md), [bridge](motor-pwm.md) and the
[simulator](../oasis_mcu/test/README.md).
