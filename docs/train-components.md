# Longitudinal simulation components

A snapshot binds ordered rolling stock to track, rail, observation and
execution models. It carries no physical authority. Keep commissioning
records separate and match the full assembly, controller and installation.
Never derive electrical or thermal limits from these simulations.

Use the OASIS Python environment with oasis_control on PYTHONPATH.
Set ASSEMBLY to the exact file from the producer's assembly index, after
checking its file SHA256 and the expected assembly revision.

```sh
python3 -B - "$ASSEMBLY" <<'PY'
import json, sys
from oasis_control.train.registry import resolve
with open(sys.argv[1]) as f:
    snapshot = json.load(f)
for identity, part in resolve(snapshot).items():
    print(identity, part["revision"], part["status"])
PY
python3 -B -m pytest oasis_control/test/test_consist.py
```

## Bindings

Component IDs have a category and persistent name. Assign a distinct
physical identity to each motor. Keep family, serial, direction, wear
history, temperature, calibrated domain and source acquisition records
with that identity. Missing characteristics remain unknown. Use
`component` to hash SI data, status, provenance, domain and exact
dependencies, then `assembly` to sort and hash the document.
`resolve` checks integrity and structure. SHA256 detects changes.
Production still needs its independent trusted selection and eligibility
checks. A component with status synthetic has no physical standing.

A consist's units are ordered. Each specifies an instance ID, vehicle
design, signed rear offset from the tracked rear in m, extra payload in
kg and zero or more mounts. Offset zero fixes the observed reference.
Mounts name a unique motor, orientation ±1, connection, offset from the
vehicle rear in m and optional positive speed factor and pickup gaps.
Use separate units for the powered vehicle and tracked wagon as needed.
Vehicle data carries axle chord and can retain axle coordinates, static
shares, wheel diameters, coupler offsets, spacing and marker registration.
This version models rigid offsets, one forward speed and one rail bus.
Additional longitudinal states would replace the rigid constraint.

For simulation build a Road per vehicle ID with rail_load.axle_load from
registered T0 along, turn and contacts, its own chord and front share.
Map the resulting roads by vehicle ID into
`consist.assemble(document, roads)`. Preserve the track calibration pin
alongside the generated roads. Use the original 0.5 mm quadrature for the
yellow reference. Rebuild roads when the track or axle geometry changes.
The road lookup uses the signed rear offset for each vehicle, evaluating
both contacts through the precomputed table. Grade and bend are axle
averages within a vehicle. Seam load is per vehicle. A bridge requires
new registered contacts and elevation, pickup, visibility and operating
checks. Bank is retained in geometry without a fitted dynamic term.

A separated simulation needs positive chassis mass, reflected inertia
expressed as equivalent kg excluding motors, and vehicle losses in N,
N s/m, N s²/m² and N m. Motor parameters include wheel force gain N/V,
powered and passive drag N s/m, reflected kg, pickup fraction, conductance
A/V and speed voltage V s/m. A disconnected drive still adds inertia
and passive drag. The simplified current law is unidirectional. The
common resistance solution models voltage sag under load. Local losses
and pickup scale each drive. A measured bus plateau skips supply
estimation. Neither feeder RMS reading measures winding current.
Call breakdown on separated models for individual forces, voltage and
current. Signed rim speed and orientation map force to forward motion.
Brake mode, reversal, thermal evolution, adhesion and compliant couplers
need further evidence. Synthetic values exercise software only.

An effective fit binds the complete context. For Motor 01 the one kg
normalization and 160 mm yellow chord belong to this reference. Keep
the joint parameter covariance, timing interval scenarios, grade ratio
and any powered-only convention intact. Never allocate that fit to a
replacement motor or payload. The measured input is a confirmed PWM
interval with an indicated plateau in V. Preserve query time separately
from exposure. Apply dispatch only to a future request. See the
revision's delay accounting and [prediction notes](train-prediction.md).

## Characterize another unit

1. Register the physical ID, mechanical dimensions, polarity, wheel
   diameter, unloaded mass, payload and marker transform. Reuse only
   unchanged verified track, supply and sensor calibrations. Compare
   snapshots with invalidated. Expire approval on any changed pin.
2. Under a separate attended request use the same vehicle, direction,
   supply conditions and optical corridors. Balance order across motors
   and days. Reserve whole excitation programs and a later repeat.
   Estimate paired powered steps, breakaway and genuine terminal coast
   before fitting additional mechanisms.
3. Weigh stock independently and compare known payload increments.
   Record free rolling without powered torque, tachometer speed and
   synchronized winding current where instrumented. Contrast repeated
   sites with opposite grades at matched velocity and voltage. Measure
   temperature to distinguish warm-up from location or voltage sag.
4. Keep unknown motor effects separate until matched data support a
   family mean and between-unit covariance. Fit shared calibration once,
   with motor-specific deviations and run blocks. Test leave-one-motor
   prediction. Common rails alone rarely identify individual forces.
   Require isolated-unit tests before combining drives.
5. Refit the affected component and dependent combinations. Check rank,
   bounds, common uncertainty, residual spatial structure and independent
   prediction. Revalidate controller timing, observation coverage and
   protective margins for the new configuration before commissioning.
