# Returning to Station

The Mac console recognizes two zero-argument commands. Use a matched
console, agents guard and Station release. The shipped return table is
empty. Parking recognition requires a registered stripe. That registration
is withheld on the [Station bridge](station-operation.md). Treat the
+40 mm objective and both stripe transforms as historical sensitivities.
Revalidate the handoff, coast and every signed correction before use.
Both moving returns and no-motion recognition remain unavailable
until their respective reviews.

```sh
train.sh preview-station
train.sh station
```

Preview reports location, rest, direct support, projected uncertainty,
the two winding distances and the proposed operation or refusal. When a
profile is unavailable it labels the historical count 59 comparison. Its
running time assumes immediate constant speed and its approach figure is
the length inside the final camera branch. Forward travel to rest starts
at dispatch. The legacy reverse interval starts at electrical zero.
Neither gives a completion or safety bound. The Station-side passive
command also exposes the source observations in JSON.

A passive check collects existing status at idle. It cannot light Aux,
reserve a drive, bind the controller, select polarity or energize a rail.
With a reviewed registration, a fresh stable window inside the goal,
valid idle zero, live sources and a clear latch give a no-motion success. No claim is needed.
An absent rear requires recent exact color rest and a compatible fused
estimate. Unresolved orientation, conflicts or an unsupported corridor
block the request. The configured Motor 01 yellow registration fixes the
physical orientation. Turning the vehicle around requires registration
review. The D4 state only describes electrical selection.

## Data and control path

1. The existing Station camera supplies registered stripe exposures.
   Exact optical fixes reach the existing conductor through its direct
   history. The same fused state, source time, covariance and common
   uncertainty feed the resident worker. No additional camera reader
   is required. The fixed identity follows the physical rear through
   reversal. No endpoint is inferred from the front stripe or a crossing.
2. The resident planner builds both windings using the 78 T0 segments.
   Rear chainage s increases forward over 9.909238597 m. Unwrap around
   the observed rear. Stripe x increases against chainage. The reviewed
   branch maps x to rear chainage using intercept minus scale times x,
   with a shared absolute registration allowance. Only the direct
   registered branch can certify docking. The previous +40 mm stripe
   projects to 145.47 or 162.11 mm under two historical constructions.
   Neither is an installed goal. Without registration, a distributed
   preview can still compare historical windings. A local preview with
   an unregistered stripe cannot infer rear chainage.
3. Check all four contacts at 0, 48, 124 and 148 mm and the padded
   longitudinal body from −40 to +200 mm over the entire move, both
   directions, uncertainty, watchdog and coast. Check the individual
   swept wheel intervals against the signed pickup corridor. Exclude
   J50–55. Require explicit reviewed pieces and consecutive optical
   coverage, including curved and graded sections. A profile must bound
   braking and acceleration across that entire terrain. The scalar bound
   deliberately covers the worst permitted section. Swept lateral
   clearance and continuous visibility require physical review.
4. Rank eligible routes by elapsed time with reserves for observation,
   uncertainty and stopping. Break ties by distance. A rejected start
   cannot initiate a search. The Mac creates one request and checks the
   fleet claim and resident challenge against the preview generation,
   operation and digest. Changed limits or selection fail closed.
   The worker and owner re-evaluate the route before dispatch.
5. The resident holds the sole lease. It borrows and restores Aux under
   the existing lighting procedure. D4 selection uses the signed jog
   interlock, zero, new independent rest, firmware confirmation and
   measured polarity. Departure requires observed signed progress.
   A local start always uses the docking count. A distributed return
   needs separate approval. It uses exact optical progress and a fused
   unwrapped state. Reduce to the docking command upstream of camera
   entry, allowing for missed frames, command delay and deceleration.
   Check every received handoff exposure against time-aligned T0 before
   switching. Reject provisional, withdrawn or contradictory fixes.
   Require continued direct support through docking.
6. Predict on every decision. Distributed age starts at the fused query.
   Local age starts at exposure. The projected position variance uses
   position-speed covariance and a separate common allowance. A recent
   confirmed running command still contributes during deceleration.
   For each paired whole-run scenario, travel to terminal rest
   includes speed times age plus future delay and squared speed
   divided by twice the scenario deceleration. Compare the RMS
   residual of zero now with waiting one observation. Use a separate
   ceiling, acceleration, future delay bound and minimum deceleration
   for protective margins. Anticipate the earliest fast-command cut
   even if nominal speed reduction needs less distance. Preserve
   room to prove signed progress before cutoff. A negative margin,
   lost evidence or a missed transition withdraws.
7. After a normal movement the worker requires electrical zero and a
   new direct rest window. An in-window result ends the mission.
   A resolved outside error can receive one smaller approved local
   correction. Each exposure must resolve the same outside interval.
   Require predicted terminal RMS error plus the retained allowance
   to beat the lower bound on the current error. Include bias and
   the full observed residual range. Replan, check the complete sweep
   and remaining mission time, require both profiles
   to support the correction and the common docking count, then repeat
   the direction interlock and departure proof. There is no recursion.
   The final independent idle verification follows withdrawal, including
   after correction. Every accepted final exposure must follow verified
   zero and fit the goal with its own uncertainty and the common term.
   Archive the park, owner journal, firmware zero,
   reservation and ticket before releasing the fleet claim.

## Stops and recovery

Supervise with the DualSense. B retains priority. The independent Uno
timeout, send-age checks, leases, feeder limits and emergency withdrawal
remain active. Never brake with opposite traction. A missed start, stall,
lost support, cancellation, protective withdrawal or interruption ends
the attempt. No automatic retry, reset or resumption is available.
Use `train.sh stop` for withdrawal. Use `train.sh attach` to recover the
existing request after a lost console. Inspect `train.sh last` and
`train.sh status`. Preserve unresolved claims and the latch. Follow
[Station operations](station-operation.md) for evidence closure. A lost
SSH monitor alone does not establish withdrawal. Existing park, cruise,
pulse and independent joystick checkerboard operations keep their roles.

## Commissioning and release

First review a physical rear mapping and endpoint independent of the
motion model. Bind the survey, panel file, supported branch, shared
allowance, target and tolerance in `oasis_control.train.home.DOCK`.
The deployed observer must report matching survey metadata on every
observation. A review of the panel alone cannot enable a powered start.
The ordinary parking window and crossing remain independent.

A reviewed entry in `oasis_control.train.home.REVIEWED` must pin the
installed equipment, geometry, assembly, timing, direction-specific
PWM limits, measured start range, minimum reliable displacement,
contact and visibility corridor, velocity and coast bounds, slowdown,
remaining time and any optional correction. Record evidence and a
revision for each direction. Keep paired decision-to-zero delays,
effective coast and signed terminal residuals for the entire envelope.
Represent stalls, dead pickup and unresolved breakaway as unsupported
operating regions. Verify each profile against `home.installation()`,
which includes the reviewed mapping, calibration, equipment, timing,
track and assembly. For the matching agents release review the identical
installation digest, stripe window, physical goal, scale and shared
allowance in the fleet receipt verifier. Its bridge table ships empty.
Update and test the signed table only
after explicit commissioning review. The installation and all entries
are part of the challenge digest. No research folder is read in
production. A short pulse cannot establish a continuous return.

Use the guarded staging and rollback procedure in the agents Station
reference. Pin both repository revisions and verify source hashes.
Stage a private overlay from that source using the active calibration
and PyAV directory. Stage the paired console with `install-client.sh`
and the matching agents scripts. Check later release layers before
any switch. Only the maintenance owner may activate a matched pair.
Preserve the Uno file descriptor and independently managed bridge,
meters, camera and conductor roles. Verify versions, source identities,
idle zero, passive refusal and existing commands. Restore the previous
matched links and affected unit configuration if these checks fail.
Preserve operator stops and pending evidence throughout. No reboot is
needed. Physical returns require a separate explicit attended handoff.

Run the following on the Mac under its activity marker in a private
checkout, outside physical timing windows.

```sh
tox -e py315
python3 -m pytest oasis_control/test/test_station_return.py
```

The focused tests use synthetic profile entries, mock time and isolated
devices. They include distributed and local origins in both directions,
a seam crossing, one verified correction and protected failures. The
precision targets of median below 10 mm, p95 below 25 mm and stretch
median below 5 mm remain engineering goals.

### Independent rest and repeat moves

At preview and again after a moving return, retain the direct observations
in `rest_exposures`. Each entry preserves its Station view, exposure clock,
check clock, stripe coordinate and conditional radius. A repeated poll
adds no sample. A conflicting fit at the same epoch invalidates the
window. The full conditional interval must remain on the reviewed
branch. Preserve missing covariance and the 2 mm policy floor. The
larger of that floor and three conditional standard deviations is a
screen with no calibrated tail probability. Apply shared registration
once to each physical comparison.

A moving return binds `park.json` to the terminal zero. Check the
installation, survey, exposure times, conditional radii and median
against the paired fleet verifier. Never use an aggregate coordinate to
repair a missing window.

Use `train.reachability.sequence` offline on a single unwrapped branch.
Supply body clearance and validated optical support separately. Each
leg needs the full failure sweep and a distinct interval for successful
stops. A contained stall cannot start another move. Recompute the next
leg from a fresh measured rest. A nonempty interval alone cannot
authorize a start.

### Joint terminal comparisons

The planner compares paired terminal errors in travel coordinates. The
same camera and goal perturbation enters each alternative. For a single
common displacement bounded by b metres, the lowest mean square benefit
of changing from h to m is mean((h−m)(h+m)) − 2b |mean(h−m)|. A wait
requires positive benefit over immediate withdrawal. The timing,
speed, support and next opportunity limits can force earlier withdrawal.
The conditional 95th percentile uses nearest rank across reviewed
scenarios. It has no physical coverage guarantee.

For rest correction the previous worst case and RMS gates still apply.
The reported deadband covers the parking tolerance with uncertainty,
minimum travel with uncertainty and the distance needed to separate
moving and holding risks. The same unknown offset cannot be redrawn
at each exposure. With statistical evidence use the rear and goal
variances minus twice their covariance for the error variance. Leave
unknown systematic terms separate. No physical profile is supplied.

The direct bridge contact in a current Station preview is a single
observation. The console compares it with the 176 mm study reference
and shows the conditional starting intervals from the resident 59 PWM,
150 ms screen. It retains the original view and fit and refuses stale
or unsupported evidence. A zero difference cannot certify rest. This
path neither opens an owner nor recognizes parking. Commissioned
targets, receipt verification and the old panel have separate contracts.
