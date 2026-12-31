# Proposed interfaces for Station revalidation

All interfaces here are private review proposals. Keep all existing owner
contracts intact. No release reads any of these files. The freeze for this
study includes both sealed sessions through 20261231T065821Z,
2L.17e transfers v1–v3, 2L.17f rail-v1 and 2L.19b’s sealed fixtures. Acquire no data for
this procedure.

## Station and 2L.19b

Reuse the native/1 owner receiver, disturbance monitoring, recovery and
held checks. The replay calls Intake.read_view once per delivery at
33d8107e2 using exact bytes, writer, receipt and use time. Its synthetic
proof cache is a test double. Older packets use the original Intake.read.
Do not parse a second copy into a second source. Preserve failures.
An original exposure may support a direct and a flow edge. A decoded
copy or a velocity derived from the same endpoints adds no independent
physical reference.

Use one immutable registration event per proposed change. Reference the
original evidence by content digest. The proposed additional traffic per
steady frame is zero bytes. No added detector, image copy, calendar timer,
fit, relay or callback is proposed. On withdrawal or silence stop using
the binding without waiting for a later success. A failed held series
stays retired. A gap starts new confirmation. The operator of the source
keeps the existing timing and scheduling rules.

Minimum event evidence includes the following.

* T0 revision and content, installation and survey, device and lens, K and
  D, mode, crop, mapping, readout and exposure parameters. Include sensor
  boot, generation, original publisher, raw and transport digests, receipt
  and use clocks, validity, exact contact, stripe, placement, camera, track,
  lock, implementation, configuration and support IDs.
* Separate camera and track proposals and their fit supports. Carry the
  fixed checkerboard geometry and distortion, anchored and projected
  correspondences with original corner IDs, excluded landmark sets,
  independent running heads, full seams, exposed sleepers, mask, reverse
  closure, quality reasons and ordered signed effects. Preserve every
  rejected case. A moved vehicle is never a fixed rail reference.
* Disjoint stationary confirmation, classifier results and demonstrated
  support by independent source. Supply absolute clearance and audited
  shape intervals. A translation-only lock cannot fabricate these fields.
  Retain independent optical owner verdicts. A successful numerical fit
  or a study replay has no implied authority.

recovery.json has partly populated fields. Its BGR proposal blocks lack
an original sensor identity. The recovery basis adds the implementation
digest to the old gapped input. The adapter explicitly compares this
extension and the original byte identity. Neither input has a usable
operating boot. The rich affirmative binding in test/qualification/synthetic.py
is a test double. Its per-block summaries and bounded support witnesses
are missing from the real affirmative interface.

### Observations from future ordinary attended operation

Use the [observational filter](../oasis_perception_py/oasis_perception/qualification/continuity.py)
only on an archive. A reviewable independent wheel/sleeper alignment
requires its own measured landmark and visible wheel, association, current
contact transform and separate pixel lineage. An independent view needs
extrinsics, common time support, observed vehicle identity and retained
shared survey terms. Save genuinely verified stationary windows before
departure and after rest with the actual operator context. Compare repeated
directions separately to detect hysteresis. Preserve illumination and
appearance changes, including wheel wear, decal shifts and coupler swing.

Keep direct-versus-decoded differences, optical flow closure and long-term
registration trends as diagnostic streams. Look for common step changes
across the wall, sleepers and heads versus changes confined to the body.
A tracker prediction, controller decision, prior estimate or posterior
cannot provide the truth label. De-duplicate endpoints across paths and
trips. An observed crossing is a candidate for review only. Never update
the live model, replace uncertainty, bridge a registration change or remove
a hold based on this observational stream.

## MegaPegasus and 2L.17e

The agreed boundary is a private sidecar and a read-only world/1 import.
Use archive.replay with the externally expected revision. Match content
digest, installation, survey and actual evidence separately. The v1
archive f6a8f5b6 contains no accepted mount. Use archive.resolve for one
print chain. The 39.4873 mm view difference is a representation change.
Do not apply it twice. The v2 example checks all 237 common survey columns
and the null absolute covariance. Preserve Estimate.record/read and
original factors. No migration, custom covariance model, posterior input,
new likelihood or query-store write is needed.

Send review events to the serialized owner with decision digest, physical
certificate, dependency, world revision, registration, affected exposure
keys, association, original epoch and clock, evaluation time, reason,
scope and exclusive expiry. Match the current identities before acting.
impacted returns all matching verification groups. The owner can retract
an active endpoint with Fusion.retract and discard incident edges. Invalidate
the predecessor cache too. On lost registration use StationObserver.accept
with absent receipt and view, or Fusion.cut for other sources. Abandon
all timelines sharing a changed railway or unknown association. Restored
positions, derivatives and confirmation remain expired. A new registration
cannot bridge a time gap by substituting a prediction.

## Serialized owner and 2L.17f

The agreement is recorded in 2L17f-to-2L20-v1 and the two dynamic
supplements in ~/.local/state/oasis/2L.20/handoff. The qualification
adapter uses archive.replay, digest, resolve, rear_uncertainty.linearize
and wheel_reference. The pinned transfer/v2 example also exercises
registered, Track.body, Estimate.compose, inverse, cross, covariance,
effects and bracket. Preserve the units, axes, parameter order, signed
columns, unresolved labels, means and Jacobians. The reference example
must reproduce its signed cancellations, 237 shared survey columns,
null covariance and clock result. No reliance on query storage layout,
optimizer state, bounded window length or compact posterior identity.

Keep raw bytes, acquisition and pixel identities, sensor clocks, exposure,
receipt, use and expiry times, world revision and content, construction,
calibration, envelope, basis definitions, source generation, registration,
epoch, support and decision digests exact. Keep the durable certificate,
independent checks, original rejection reasons and review ancestry after
dynamic eviction. A support event can be withdrawn independently of
the certificate. Revoke the model decision and descendants on a
construction change. Never restore current support from an archive.

[Barrier](../oasis_perception_py/oasis_perception/qualification/invalidation.py)
implements station.invalidation/1. The canonical body binds world,
association, camera, registration, generation, epoch, source and review
clocks, a contiguous sequence, decision and dependency IDs, review ns,
scope and the exact affected evidence set. The event key hashes that body.
Resolve the full set through a trusted dependency index on changes.
Dispatch before the next observation, query **or delivery of an outstanding
asynchronous result**. Apply the complete cut synchronously. Acknowledge
the exact key, binding, sequence and application time. An identical retry
gets the same receipt. Reject conflicting or gapped events without
acknowledgement. Ignore a stale generation or epoch without cutting a
replacement. Any uncertain application withholds eligibility. A cut
requires a new independently confirmed epoch. The owner remains
responsible for atomic scheduling, pending replies, precursor removal,
authentication and transporting the acknowledgement.

The sealed 2L.20 transfer/v1 manifest digest is
0a1da292d207a2d76750697bd5788cf0719e1bc5dd28ef8b5df98903f771b132.
It contains a recording callback double, expiry, rollback, restart,
changed dependencies, loss, known-good synthetic decisions and six
archived optical inputs. Compare Jacobians and coordinates with rtol
1e-11 and atol 1e-10 in the original units. Identity, selected sites
and threshold branches must match exactly, including 2 px and its next
representable value. The sealed checks passed locally with NumPy 2.5.1
and 2.5.5. The 2L.17f owner independently reported the same decisions
and Jacobians against its optimized implementation in rail-v1/qual.log.
This finite test cannot certify all numerical changes. The pinned suite
also exercises actual Fusion.retract and cut with synthetic flow rows,
checking both incident pairs and rejection of the retired epoch. No
rebase or performance-branch dependency.

## Continuous native geometry and 2L.19c

Use the [time-varying review](station-revalidation-loading.md) as an
offline post-validation consumer. The immutable exposure is the join.
Preserve native/1. Keep one previously recorded packet and state reference
per terminal with the calibration, source, epochs, stamp domains and
exclusive expiry. Reference the available evidence by digest. Preserve
separate camera and rail fits, state uncertainty, withheld physical
landmarks, pixel ownership, support interval in material chainage, masks,
ambiguities and negative verdicts. Dynamic owner fields are mapped by
an explicit synthetic example pending an independent positive export.
The rich summaries are a proposed offline view and do not require new
processing, scheduling or fields on Station. The rail-v1 samples are
mathematical examples and cannot supply the absent physical evidence.

## 2L.16, 2J.21 and release review

Keep the original optical acceptance, physical labels and reader.
Any future change to recognize a transferred physical certificate must
be reviewed by those owners. Never submit it as replacement sidecars.
Do not promote diagnostic replays to independent confirmations. An
implementation change requires an audited before/after replay case digest
and explicit reviewed mapping, including negative cases and rejected
generations. Rechecking a restored calibration needs new evidence even
after a bit-identical rollback.

The source path is the camera and original T0 contact candidate, then
[Stripe](../oasis_control/oasis_control/train/stripe.py), its registration,
supported direct observation and age, and
[Operation](../oasis_control/oasis_control/train/operation.py) and
[Cruise](../oasis_control/oasis_control/train/cruise.py). Retain the
installation review comparing the J76 resources, optical delta, exact
binding, fleet client, assembly and controller. Preserve separate baseline
and candidate identities in the 2J.22i kit. Leave the current cruise-only
path, ordinary policy, observer, all trips, booking and controls unchanged.
The owner review of installation and motion remains independent.

## Using the API

The versioned positive example below is synthetic and can be run from the
private clone root with NumPy. The test module contains the complete JSON
field layout. Use independently pinned owner exports in any later study.

```bash
PYTHONPATH=oasis_perception_py:oasis_perception_py/test/qualification python3 -B - <<'PY'
from synthetic import samples
from oasis_perception.qualification.review import decision
base, fresh = samples(8., 2.)
print(decision(base, fresh, 201, 1, "now")["action"])
fresh["modes_mm"]["bias"] = None
print(decision(base, fresh, 201, 1, "now")["sites"])
print(decision(base, fresh, 400, 1, "now")["action"])
PY
```

The answers are combined, one proposed mark and hold at expiry. The
caller supplies trusted, independently sourced versioned inputs and
checks origin, calibration, epoch and retention. Evidence IDs and
disjointness require honest source provenance. A forged label cannot
be detected solely by comparing strings. Treat the current Python
implementation as offline review code. The archive rechecks external
files under the supplied root and fails on missing or changed pins.
