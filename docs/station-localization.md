# Station exposure evidence on MegaPegasus

Station owns calibration, physical registration, electrical protection and control.
It never waits for room state. MegaPegasus can use a projection for display
without authorizing a contact. An independent imprint of an exposure in the
room stream does not create another physical observation.

## Paths and deployment boundary

```mermaid
flowchart LR
  I[Station exposure] --> N[Local measurement]
  N --> S[Station checks and protection]
  N --> A[MP native adapter]
  I --> V[Existing video decoder]
  V --> R[Print pose and independent rail evidence]
  V --> D[Direct image detector]
  D --> H[HUD]
  R --> P[Room history and scene]
  A --> J[Bounded exposure owner]
  P --> J
  R --> J
  V -. independent search .-> X[MP derivative]
  X -. qualified result .-> J
  J --> C[Reversible preview]
  J --> E[Exact-only replay]
  J --> Q[Bounded diagnostic output]
```

The standalone `oasis_visualization/station_localization` target is additive.
In its default configuration it reports evidence only. It reads
`/station/optical/contact`, `/oasis/station/mount_evidence` and
`/oasis/world/cameras` with sensor QoS. It creates no decoder, detector,
service client, command endpoint, render target or active tracker writer.
There is no approved binding for a legacy v1 contact. Dotted edges require an
independent MP producer. Station v1 does not provide the new fields. A release
of this receiver alone cannot demonstrate a native-first moving contact.

`/oasis/station/exposure_evidence` carries version_id 1 JSON in
std_msgs/String. The optional boolean audit parameter sends the same rows
to stdout. Archive raw bytes separately when full capture is needed.
Parse integers losslessly. ns is the Unix exposure stamp. rx, applied,
consumed and sink are local steady nanoseconds. sink records dequeue before
serialization. It is never a timestamp for a remote consumer. The queue
holds 128 events and drops new diagnostics on saturation. drops is cumulative.
State changes precede this handoff. The single ROS owner serializes
lightweight, bounded callbacks. One 5 ms timer expires provisional work,
independently of the normal public tracking cadence. No publication timer
precedes provisional application.

| Kind | Interpretation |
|---|---|
| native | Producer writer, digest, raw payload, hardware sequence, sensor stamp, grid, candidates, rejection or selection. A selection records the immediate local consumption where available. |
| mount-evidence | Original v1 text, writer, mode, rail status, survey, original observation, mount revision, HUD support and reasons at arrival. |
| camera | Exact exposure join as known now. Later arrivals may change the reasons. No new physical sample. |
| invalid, binding, late-or-full | Parse, epoch or capacity failure. Preserve the loss. No exact miss implied. |

Use [StationReasons](../oasis_visualization/src/train/station_diagnosis.cpp)
for the detailed diagnostics. A missing raw record with only the historical
unavailable summary yields support_unavailable_unresolved. Empty reasons
are never sufficient for qualification. An invalid pose or covariance,
unsupported body, wrong survey, stale support, displacement, inadequate rail
support and contradictory copies remain separate. Private HUD consumers can
supply independent scene, observation and track checks without delaying the
receiver. Keep direct yellow appearance, end-only and short associated states
independent of physical support. Leave conflict visible. The Hallway outline
and its input stream are unaffected.

## Physical and temporal interfaces

The optional binding file names a session, generation, calibration, writer,
clock, detector, video_writer, lens, crop, pixels, survey, map, room, mount,
stock, model, origin and result_writer. See
[StationBinding](../oasis_visualization/src/train/station_shadow.hpp).
A binding identifies a reviewed registration and current independent origin.
Treat producer publisher identity, room generation and mount revision as
separate fields. An observer restart must not reuse a serialized live lock.
No replay setting is accepted by the node. Require exact source boot,
hardware sequence, sensor ns and exposure ns before associating derivatives.
A decoder stamp alone is insufficient.

[Native parsing](../oasis_visualization/src/train/native_wire.cpp) keeps the
legacy rejection, counts and grid. The proposed optional metric_contact
extension supplies a signed supported reference with uncertainty and shared
factors. Preserve lens, print, body, mount, timing and rail terms by identity
and sign. Unknown absolute or dynamic errors remain unknown. Do not update an
absolute room estimate from a rail-relative statistic without a justified
transformation and cross covariance. The calibrated Motor 01 rightmost wheel
coordinate increases left from J0. Apply the fitted +0.07190033584060984 mm
once to a fresh qualified edge. Never add it to a legacy s_m. Check the MP
rear reference, stock, motor, coupler, direction and loop wrap independently.
No recorded still fit establishes a moving error envelope.

[Station features](../oasis_visualization/src/localization/station_features.hpp)
describe an optional compact set of already measured corners. A signed,
visible subset with registered physical IDs and known relief can give a
conditional early camera fit. It needs independent global identity and
orientation. Projection residuals alone do not provide pose. Neither this
side channel nor the proposed contact extension changes the installed
512-byte report.

```mermaid
stateDiagram-v2
  [*] --> Open
  Open --> Preview: qualified native
  Open --> Exact: independent MP
  Preview --> Exact: replace and replay
  Preview --> Open: expires
  Preview --> Withdrawn: contradiction or retirement
  Exact --> Withdrawn: withdrawal
  Withdrawn --> [*]
```

The [owner](../oasis_visualization/src/train/station_shadow.cpp) uses separate
combined, native and exact OpticalHistory instances. Replay dependent decisions
after replacement or retraction. Never let a late preview displace exact
evidence. Keep other-camera observations in the same replay order. Search
the whole panel independently for exact work. A missing or unregistered
search is distinct from a verified miss. The proposed
`/oasis/station/search_result` OpticalMeasurement adapter is active only
under a pinned binding. Preserve the MP receipt separately from native
lineage. Do not route previews through the existing production apply path.

[StationAt](../oasis_visualization/src/localization/station_policy.hpp)
runs locally after map, identity, validity and pose checks. An independent
measured mount at the exact exposure survives an onboard grid conflict.
After that tick the ordinary display policy permits only a held mount
through the original deadline. Strict mode requires alignment on propagation.
Rail-only prediction always needs alignment. A held pose never becomes a new
measurement. Keep display lifetime (135 ms), preview retention, replay history
and the Station conductor (215 ms) distinct.

## Release and withdrawal

Build only against verified message definitions, OpenCV and the actual room
environment. Run test_station_shadow and the visualization suite in an
isolated domain. Check the loaded renderer, camera, tracker, survey and
protected identities before and after. First install the independent binary
in a private versioned prefix. Never export that overlay to an existing
service. Under a separate supervised window verify ownership, continuous
neutral input, capture and camera cadence, electrical health, Kodi, HUD and
both GPU monitors. Test loss of management with a local timer before any
activation. Start unbound. Compare paired exact exposures and first consumer
events under load. Preserve live rejections. Promotion requires independent
qualification, decoded controls, owner review and a separate grant.

For rollback stop and disable only the new unit after confirming its unit,
prefix, executable and invocation. Remove only its identified configuration.
Verify absence of the process and its publishers and recheck the original
units, loaded hashes and independent supervision. Do not restart the renderer
or controller to recover a diagnostic observer. Rollback cannot restore an
invalidated origin. Keep a protective withdrawal latched. Seal source,
identities, raw evidence, test results and postflight per transaction.

## Exact Station display joins

[SelectStationDisplay](../oasis_visualization/src/ros/station_display.hpp)
selects a delivery of the original pose. Call it at the image deadline
with the local room history, exact direct measurements and the original
mount record. A matching map, generation, observation, covariance and
expiry are required to recover a missed direct message. An older room
prediction cannot replace a measurement. A direct and relayed disagreement
withdraws the projection. A grid disagreement alone still permits an
independently measured board. Repeated room packets cannot restore a
withdrawn measurement. An aligned rail prediction can only be released
with its original source, publication and receipt stamps.

Use CheckedStationSupport separately with the installed track identity
and lens. It can veto existing eligibility. It cannot grant support from
a camera, stale sample or missing record. Apply StationLocation and the
full existing contour checks afterward. The release HUD needs a separate
integration of these helpers. No change to subscription topology follows
from building the library.

Camera records may include the original room writer, source_status,
published_ns, room_receipt_ns, grid_receipt_ns, source_pose_m_xyzw
(T0 translation in metres then quaternion x, y, z, w) and source_covariance
(row-major 6 × 6, metres and radians). These are raw wire values. Only the
separate status and measured fields describe acceptance. A contradictory
replacement of a consumed measured mount retires the bound tracker, even
if the derivative has already been emitted. A late native grid correction
alone preserves an independent measured mount.

## Tracker and room owner

TrainTracker shares the existing room contact subscription. At startup
the read-only station_binding path defaults to empty. Leave it empty
for the current grid-only Station. A future reviewed live binding uses
the fields above except result_writer, with map as the decimal J1
revision in ns. A change of map, room generation, source, or clock
rollback retires the binding. A manager restart requires a fresh review.

[StationTrack](../oasis_visualization/src/train/station_track.cpp)
applies a qualified packet in the callback, before the grid join.
The causal filter and scene queries see one provisional Station slot
per exposure. The steady and Unix clocks both enforce 250 ms.
An exact decoded event replaces that slot and replays subsequent state.
Only the exact-only log publishes observations. Already issued snapshots
remain historical. A later camera withdrawal invalidates the room pose
and removes pending previews. It cannot recall an already published
exact observation. With a binding active, optical/v3 station rows record
exposure, version, decision, steady receipt, application and query ns.
The query measures local availability. Measure remote consumption
separately.

The reliable mount and reliable localization copy can wake the same
Station optical worker. Require the measured T0 exposure including a
valid pose and covariance. A held camera or predicted rail fit cannot
replace that input. An explicit same-stamp producer withdrawal or
disagreement closes the room entry even if a duplicate arrives later.
