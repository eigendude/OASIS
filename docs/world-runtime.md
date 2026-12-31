# Accepted T0 geometry on MegaPegasus

The perception launch creates one separate **world_model** process on
`oceanplatform`. The node owns the [archive](world-archive.md). Its
readers are the world evidence pipeline, late subscribers to the
geometry and priors, and the offline replay tool. The existing tracker,
LandmarkMap and optical producers still use their installed inputs.
They neither block on the writer nor consume a restored observation.
There is no change to td5 admission or protection.

## Ownership and recovery

The default path is `$XDG_STATE_HOME/oasis/world/world.db`, with
`~/.local/state` as the fallback state home. Hold the sibling .lock
advisory lease throughout the process. The offline acceptance calls use
the same lease. SQLite rolls back an interrupted transaction at writable
startup. Keep any hot journal with the database. After verification of
the hash chain, the owner caches the head. Disk writes happen on
acceptance, never at frame rate. Each accepted revision stores a full
snapshot. Plan storage and startup time accordingly. There is no pruning.

On first use the installed `oasis_visualization/config/train.yml.gz`
and optional `OASIS_LANDMARKS` seed the archive. The installation
identity is lowercase SHA256 of each original file, scene first, joined
by a slash. The NPZ survey hash, installation identity, world digest and
parent-linked revision have different meanings. On restart the checked
head wins. An installation mismatch leaves geometry detached and exposes
no priors. No silent rebase onto a new track or calibration is allowed.
Raw scene and room files remain necessary for older readers and meshes.

A trusted local reviewer supplies an object with schema `oasis.accept/1`,
`parent` equal to the current revision, `action`, `reviewer`, `evidence`,
`stamp_ns` and `clock`. Write and sync a temporary file in the same
private directory and atomically rename to `<parent>.json`. The owner
polls once a second. Only a matching parent can commit. The new head
selects a new filename, so a crash after commit cannot apply it twice.
Check the new revision in the archive. A bad decision leaves the old
head in place. Replace the invalid file after review. Retain the original
evidence separately. Digests protect identity, filesystem access governs
acceptance. No ROS subscriber can commit. Never put raw frames in the
control directory.

| Action | Required content and effect |
|---|---|
| survey | The complete reviewed `world`, including evidence, uncertainty, parent relationships and any approved rail changes. Match the installed calibration and survey. Clears every mount. Use a new physical installation identity when replacing a compiled survey. |
| mount | `camera` and the independent full `mount` defined in the archive contract. A new epoch is mandatory even after retirement. Preserve physical device, lens, intrinsics and grid separately. The saved pose is parent from camera. |
| refine | Same fields, same identity, epoch, parent, stream and reviewed limits. Distinct evidence and newer exposure. Checks both the last fit and the original mount, including after restart. Default replaces the prior with a reviewed fit. Optional `combine=true` preserves the raw fit and stores a separate `posterior`. Use only with complete signed errors and distinct evidence. Unknown systematics or a singular innovation prevent pooling. |
| retire | `camera` to remove from the next snapshot. Relocation and recalibration require a new epoch. |
| rollback | `target` is an earlier revision. Append its contents under a new revision and preserve the old chain, replay guards and original epoch anchors. Restore matching physical inputs separately before changing installations. |

Mount `limits` contain positive integer `max_age_ns`, `translation_m`
and `angle_rad` for compatibility. These are supplied by the consumer.
No default Station limits are implied. The operable interval is the
intersection of exposure validity, age and dated parent validity.
An old unbounded archive entry can be replayed but cannot enable the
runtime comparison without reviewed limits. A movement, stream, optical
identity or displacement mismatch quarantines the prior in memory.
Release a new physical epoch explicitly. Restart always requires a new
independent observation after startup. Partial views, predicted poses
and a retained prior cannot count. Recheck the revision, temporal support
and operation-specific applicability at use time.

## Additive interfaces

Existing ROS topics retain their semantics. Except for the first row
these are UTF-8 JSON in std_msgs/String. Times are integer ROS ns unless
a source clock is named. Covariances are in SI and radians, with fixed
XYZ rotation after XYZ translation. Signed factors identify ordered
latent columns. Input bounds are preserved separately and apply only
to their stated inputs. Null means unavailable. Always retain the full
companion row with a marginal.

| Topic | Schema and consumer contract |
|---|---|
| /oasis/boxcar/pose_with_covariance | geometry_msgs/PoseWithCovarianceStamped. Same T0 pose, query stamp and row-major 6×6 SceneAt marginal as SetCar. Includes legacy floors. The pose topic is unchanged. |
| /oasis/boxcar/state_evidence | oasis.boxcar/1 from the same callback. Installation, query_ns, observed_ns, view mask, unwrapped [m,m/s], flat 2×2 covariance, xyz_xyzw, legacy_covariance, unresolved effects. A later query of the same observation adds no evidence. |
| /oasis/world/map_source | oasis.map-source/1 retained by LandmarkMap. map_ns joins the map stamp, survey_ns is publication time. Compare J1, all joints and the full received survey including off-diagonal terms to the installed scene. Desks reflect the effective live parameter and have no inferred covariance. |
| /oasis/world/geometry | Retained oasis.geometry/1, revision and full accepted world, null while detached. |
| /oasis/world/priors | Retained oasis.priors/1. Match revision and installation. Quarantined cameras excluded. Use posterior when present, otherwise pose, for search only. current is always false. |
| /oasis/world/station_relative | On-demand oasis.station-relative/1. Exact source stamp pair of Station pose and mount_evidence v1, map binding, grid, K/D and track checks. Conditional body at J1 in optical coordinates, shared cross block and separate transported remainder. The v1 pose lacks a hardware identity binding. No admission or persistent update. |
| /oasis/world/vehicle | On-demand oasis.vehicle/1. Checks source identity, order and the full axle pose. Preserves input, conditional body at fixed chainage, dpose_ds, pose_state_term and pose_state_cross_term. The latter two are J Pss Jᵀ and J Ps,[s,v]. No assumed independence or total. |
| /oasis/world/visual_evidence | New producer input, one of the three schemas below. The existing Station v1 and Hallway raw plane alone do not meet this contract. |
| /oasis/world/observation | Volatile oasis.observation/1. Exact input, receipt, exposure, deadline, T0_from_optical and optional feature or plane results. Never use after expiry or a revision change. |

### Producer contract

All three inputs include `schema`, `revision`, `camera` and `mount`.
Use the accepted parent, epoch, identity, survey, world and limits.
Provide original support locator, site-indexed signed residual vectors,
sources, stream boot and generation, ROS exposure and receipt clocks,
equal observed and exposure stamps, receipt and until. Only a validated
`independent-full` fit qualifies. Each output estimate carries mean,
factors, unresolved, first-order conditional and nullable absolute
covariance. Preserve exact bounds as `bounds` at source.

* **oasis.visual/1** supplies the independent exposure alone.
* **oasis.feature/1** adds vehicle and unambiguous branch IDs, unique=true,
  unwrapped local optimum s_m, sources and five estimates. Supply pixel
  [u,v] in the calibrated grid, feature XYZ in the rear axle body, wheelbase
  in m, time_error_s as a signed clock correction and target as unwrapped
  chainage in m. A matching second sample within the age window adds
  [s,v], lag cross-covariance and elapsed seconds. A bracket adds seconds
  from the first exposure to the interpolated crossing. Retain the first
  exposure and bounds. Never difference repeated tracker queries.
* **oasis.wall/1** adds the original `plane`, disjoint_support=true and
  same_ros_clock=true. The visual producer must establish both assertions.
  Match `identity.depth` calibration, frame and uncertain rgb_from_ir,
  and `stream.depth` clock, boot and generation. The W0 observation has
  schema oasis.plane/1, surface W0, sensor, frame, calibration, boot,
  generation, clock, latest exposure_ns, evidence, validity, reasons and
  spatial support including count, extent_m, evidence and exposures_ns.
  Normal points toward the camera, n·X + distance_m = 0. The 4×4 covariance
  includes the supplied factors once, tangent to the unit normal in the
  first three rows. Null boot supports historical decoding only.
  Compare the two normal tangent components and distance. Keep the same
  innovation for every correlated target in a replay. T0 stays fixed.
  A single plane cannot determine X, Z or rotation about +Y. A board
  standoff or rail-to-wall tie needs independent physical support.

The executable examples in
[test_world.py](../oasis_perception_py/test/test_world.py) include full
round trips for the writer, the three producer schemas and message CDR.
The node has no authority to infer missing boot, timing, calibration,
lens or support identities from a legacy stamp.

## Propagation matrix

| Source → quantity | Preserved or computed | Remaining uncertainty or approximation |
|---|---|---|
| Room, surfaces and mounts → landmarks | One physical graph. Compose lever arms and transport named shared errors. Store each optical correction under its original calibration. | Unknown wall flatness, furniture relocation, standoff and print warp. Old zero board covariance cannot establish accuracy. Native floors remain model assumptions. |
| Tags, board, K/D → pose and rays | Full joint print covariance, perspective and equidistant derivatives, rigid and pose sensitivities, shared cross-camera blocks and triangulation. | Weighted native membership, ambiguous correspondences, lens drift, IMU timing and alignment need upstream evidence. Preserve rejections. |
| IR depth → W0 → RGB | Rotate the normal and subtract its dot product with extrinsic translation from distance. Differentiate both including common extrinsics. Reject overlapping support. | Reflections, depth-scale error and varying wall shape persist. No automatic plane assimilation. |
| Camera and survey → relative pose | Shared J1 translation cancels at J1. Retain signed camera-body cross terms and remainder. | Unknown rotation linkage and floors remain in the native remainder. Unidentified state-to-survey covariance prevents a total from the tracker output. |
| Supports → contact, grade and body | Full 237×237 contact basis with shared seam. Hermite weights for XY, linear Z and bank. Grade covariance uses signed adjacent differences divided by nominal arc. Three iterated chords retain both axles and wheelbase. | Legacy registration is carried. Independent bedding and common plate scale are construction sensitivities. Grade-dependent offset uncertainty, sag, bank, tangents and secondary rotation coupling are unresolved. Weak roll or pitch can be dominated by higher-order error. |
| Pixel → chainage, velocity and crossing | Local reprojection derivative includes camera, feature, lens and rail. Sum the signed columns before forming outer products. Shared clock offsets cancel. | Local linearization assumes unique association, fixed branch and no unobserved winding. Within-bracket acceleration is unresolved. Legacy v1 contact has insufficient support for this update. |
| Crossing → stop and display | Offline signed delay and deceleration sensitivities, frame-keyed conditional products and preserved legacy pose. | Braking, traction, controller delay, latency and display alignment need independent evidence. No change to controller, stopping, thresholds or HUD policy. |

A shared residual uses the same ordered factor IDs in every occurrence.
Storing a marginal twice, or combining a total with its own root, counts
the same evidence twice. Different exposure stamps alone never establish
independence. The current controller and historical bag readers require
no new node, message type or commissioning step.
