# T0 world archive and correlated measurements

This is an offline library and review format. No node opens an archive
automatically. A survey, a camera calibration and an operational
authorization are separate records. A successful replay always reports
`current=false`. The ROS graph, physical installation, detector, controller,
protection and deployment remain unchanged.

## Read and reproduce

From the OASIS root with NumPy, OpenCV and pytest available locally,
use a disposable database for the example. The first argument to
`survey.load` is the exact scene and the optional second argument is an
explicit compiled room override. The reader ignores environment overrides.

```sh
export PYTHONPATH="$PWD/oasis_perception_py"
python -m pytest -q oasis_perception_py/test/test_world.py
python - <<'PY'
from pathlib import Path
from tempfile import TemporaryDirectory
from oasis_perception.world.archive import accept_survey, replay, resolve
from oasis_perception.world.survey import load, track

world = load(Path("oasis_visualization/config/train.yml.gz"))
with TemporaryDirectory() as directory:
    path = Path(directory) / "example.db"
    revision = accept_survey(path, None, world)
    _, record = replay(path, revision)
    board = resolve(record["world"], "board", "station")
    j1, j2 = track(record["world"]).contacts[1:3]
    print(revision, board.mean, board.covariance, j1.cross(j2))
PY
```

For an existing file, use
`python -m oasis_perception.world.archive FILE --revision SHA256`.
A missing revision, broken parent, corrupt payload or unsupported edition
fails. Omitting the revision reads the head for inspection only. Archive the
actual revision bytes. Reconstructing a matrix root on another numerical
runtime can change the least significant bits and hence the digest.

## Wire contract

[archive.py](../oasis_perception_py/oasis_perception/world/archive.py)
owns schema `oasis.world/1`. The revision ID is SHA-256 of UTF-8 JSON
using Python sorted keys, ASCII escaping, finite numbers, no whitespace
and separators comma and colon. Each complete snapshot contains format,
parent (null at root), world and mounts. The world ID hashes the world
alone. A digest identifies content, it does not authenticate an operator.
One SQLite file per linear history. Only the archive writer should have
write access.

| Record | Required semantics |
|---|---|
| World | T0, survey revision, calibration revision, evidence locator or digest, sources and named physical frames. The compiled scene import uses the track SHA and the scene SHA with optional room SHA. Preserve both original files. |
| Physical frame | One canonical ID, parent, kind, evidence and local parent-from-child pose. Kinds are surface, landmark, mount and structure. Optional integer stamp_ns with clock and inclusive until_ns give survey validity. Null historical stamps mean unknown. Resolve returns historical geometry without a current-validity claim. |
| Correction | A view key under the physical frame, local delta, calibration identity and evidence. Compose physical × delta. Physical print, shared optical, Hallway and Station are choices for one object. Do not average them. A replacement board has no inherited deltas. |
| Estimate | Mean SI vector or rigid 4×4, factors by source, unresolved terms. A missing factor with no uncertainty declaration is rejected on persisted measurements. Exact constants in memory need no factors. |
| Source | Globally scoped ID including generation, positive ordered column count, kind and evidence. Kinds distinguish measurement, calibration, model and construction. Record distribution, units, raw support and any bounds in the cited immutable evidence. Different keys imply independence **only for the identified part**. Put correlated effects in one block. |
| Rail extension | All underside rows, turn, bank, XY slopes, nominal chainage, contact residuals, joint root and legacy local marginals. The seam repeats the same latent variables. Tangent and bank uncertainties absent in the legacy data remain unresolved. |
| Mount | Camera key, device and lens, grid identity including crop and binning, width, height, lens calibration and intrinsics, physical parent, reviewed mount epoch, world digest and survey. Pose is T0 from optical at the camera centre. Parent records attachment, so do not compose its uncertainty again into this total estimate. |
| Observation | Stream boot, generation and clock IDs, exposure_ns, observed_ns, until_ns on that clock, receipt_ns and receipt_clock. All times are integer ns. Keep support identity, signed pixel residuals by site, source definitions and independent-full validated status. Support must point to original measurements and acceptance evidence. Keep rejection reasons and rail lines with their original tape. |

The exact small synthetic record in
[test_world.py](../oasis_perception_py/test/test_world.py) exercises a
camera reload. The library checks shape, identity, ordering and eligibility
flags. It cannot verify the physical truth of a stamp, a detector's support
classification or the contents of an external evidence reference. The
importer preserves uninitialized prints as metadata, never creates a pose
for them, and keeps local corner departures from a plane. The legacy
binary has no general object hierarchy or acquisition times. Supply the
original room and evidence when those are needed. Desk poses are distinct
from a camera on a movable desk. Do not promote an old seed to a mount.

## Writes, crashes and relocation

1. An offline owner calls `recover(path)` on an existing writable file
   after a crash. SQLite rolls back an interrupted transaction on opening
   the database for reads with write access. A read-only client leaves a
   hot journal for the owner. Do not delete the journal. A failed initial
   write can leave no revisions. Corruption fails closed. Read an earlier
   pinned intact revision for diagnosis.
2. `accept_survey` appends a reviewed physical revision and clears every
   camera prior. `accept_mount` copies the physical record unchanged and
   replaces one reviewed epoch. Both compare the expected parent inside
   BEGIN IMMEDIATE, check the chain, insert one complete snapshot and use
   SQLite full synchronous commit with fullfsync on macOS. Readers can
   recover the old or new commit. Keep a consistent database backup when
   the writer is idle. There is no automatic promotion or pruning.
3. A new [Session](../oasis_perception_py/oasis_perception/world/restart.py)
   compares an explicitly pinned revision, world, device and optics.
   The saved estimate is only a search seed. Pass a new boot, generation,
   source clock and start stamp explicitly. A changed source session needs
   its own comparison. Never order different clocks by numeric value.
4. Only a fresh, unexpired, strictly newer, independently validated full
   visual solution can be returned, at its own exposure. The caller
   supplies the allowed age and pose differences. An incompatible pose,
   changed identity, revision, attachment, movement or settling quarantines
   the seed in that session. There is no running average, persisted
   confirmation, camera-to-world write or retry. A relocated mount needs
   explicit review and a new epoch. Partial views, predictions, auxiliary
   lines and optical flow cannot confirm it.
5. This API is for review. It rereads the history for integrity and
   compares a revision at observation time. It offers no real-time lease,
   admission, continuous freshness check or atomic operation reservation.
   A runtime consumer must separately pin the operation frame and
   invalidate changes through terminal evidence. A fixed reviewed optical
   profile with fresh checks is distinct from dynamic calibration.

## Error model

[factors.py](../oasis_perception_py/oasis_perception/world/factors.py)
uses the existing Placement convention. Rotations are fixed parent-axis
small angles at the translated centre, ordered after XYZ. A source block
has independent unit-variance latent coordinates. Its signed columns map
them into metres, radians, pixels, seconds or the stated derived units.
For a function of several inputs, sum Jᵢ Fᵢ by source **before** multiplying
by its transpose. Cross-covariance is the sum of Fₐ Fᵦᵀ over matching
sources. Correlated residuals include both cross terms. A marginal
already contains its shared modes. Never add the same marginal and its
root. A zero legacy board matrix is absence of a measurement. The
conditional product `a.cross(a)` is available for diagnosis, while
`a.covariance` returns None if unresolved terms remain.

| Module | Inputs and interpretation |
|---|---|
| [survey](../oasis_perception_py/oasis_perception/world/survey.py) | Reads oasis.train/2 and optional oasis.landmarks/1. Symmetrizes only within the legacy reader tolerance and checks PSD. The symmetric root preserves signed off-diagonal blocks. Use resolve for conditional frames. For the legacy registration convention, registered adds the same J1 contact translation columns once. Shared angular alignment and survey-to-optics dependence remain unknown. Use explicit factors for a new survey. |
| [optics](../oasis_perception_py/oasis_perception/world/optics.py) | Lens order fx, fy, cx, cy then no D for pinhole, four equidistant coefficients or five OpenCV plumb-bob coefficients. Use the matching calibrated grid. Inverse rays assume a locally invertible branch. Triangulation solves the sum of orthogonal line-projector normal equations including nonzero residuals. Check geometry, parallax, association and temporal support independently. |
| Pose sensitivity | fit_pose linearizes an existing unweighted optimum with fixed correspondences. Its signed input is pixel minus projection. A weighted native fit needs the actual weighting and accepted hypotheses. A planar ambiguity, clipping or branch change needs separate hypotheses. |
| [rail](../oasis_perception_py/oasis_perception/world/rail.py) | Periodic Hermite XY, linear Z and bank. Right derivative at knots. The three chord iterations share both axle and survey errors. constrain performs a single linearized correction at a unique local fit. Resolve association and direction beforehand. Project any vehicle point through the resulting body and camera with the same factors. |
| [panel](../oasis_perception_py/oasis_perception/world/panel.py) | Historical Station replay only. Convert the joint absolute Rodrigues, translation and edge-offset covariance with dR Rᵀ, then invert. The two rays reuse end u. Outputs are T0 contact, positive-right board coordinate, edge X and side Y in metres. Board and height are explicit inputs. An uncommissioned or missing ensemble cannot inherit the previous one. |
| Timing | Form clock differences in integer ns before conversion to SI. Model timestamp errors as shared offset, drift and exposure-local terms. Use unwrapped chainage and independent support. speed, crossing and stop propagate correlated first-order errors including lag and signed constant-deceleration travel. Crossing is relative to the first exposure. These calculations make no decision about controller adequacy. |

Keep deterministic bounds outside the stochastic blocks. An interval,
a threshold, a placement estimate and a bias are different quantities.
The conditional model excludes unknown systematic error. Independent
calibration sessions and physical measurements are needed for absolute
coverage. Never narrow a protective allowance from a replay.

## Additive integration proposal

Keep the current ROS messages and topic names. A sibling
`/oasis/boxcar/pose_with_covariance` could carry the existing T0
PoseWithCovarianceStamped from SetCar at the exact legacy stamp.
That matrix remains conditional. It cannot recover lost correlations.
A separate versioned evidence record should key world and calibration
digests, source boot, publisher generation, integer exposure and query,
frame, branch, validity and support. Carry the signed factor blocks,
basis generation, covariance order, unknowns, bias and bounds separately.
Bind camera, rail, vehicle and projection consumers to that record.
Archive publisher and receipt identities alongside it. Never infer
independence from two ROS messages or two services. No interface change
is made here.
