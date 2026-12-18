# Adaptive local repositioning

For a forward circuit and a return from the right, see the separate
[standing lap experiment](train-lap.md).

This opt-in profile uses the [repositioning workflow](train-reposition.md)
with one preapproved lease and two independent processes. Station's existing
conductor alone writes PWM. A driver requests the signed setpoint. A separate
supervisor must see matching evidence and keep permitting it. Neither role
can rearm an ended session or clear E-stop. Normal runs retain their A
confirmation. B, manual takeover, neutral re-entry, hold, free, park and kid
mode routing remain in their existing control path.

## Entry and verification

Prefer the [persistent Station procedure](train-restart.md). A private
`autonomy.grant_directory` is configured once with startup autonomy off,
no fixed writers, and the standard two-second dwell. The operator's
bounded authority is separate from the conductor's lifetime. Do not
change a running policy, synthesize a writer identity or use this path
to clear E-stop. Use the running bridge and Uno. Defer unqualified resets and uploads.

Before issuing a grant, obtain the current idle epoch, warm the camera,
confirm a stable calibrated pose, fresh control streams, released ownership, no fault
or lease, zero feedback and enough time for the whole recording. Start
both standby roles using the same `--approval "$INBOX/$EPOCH.active"`
and distinct fresh writers. On Station, call `train.grant.issue` from
the trusted local orchestrator with a `Grant` bound to that epoch, the
exact driver, supervisor and camera GIDs, mode, entry and Station's
monotonic time plus at most 15 seconds. Do not issue before standby.
The conductor alone claims the pending file. Both roles check the active
record against running status. A late request cannot extend a lease.
End both clients and verify revocation and fresh zero before replacing
them. Retired files do not authorize another epoch. No restart or
feeder change is needed just to replace these clients.

For dynamic live grants the conductor journals pad availability independently
of command, heartbeat and supervision leases. Each expires in 250 ms.
A delivered B stops immediately. A reconnect needs neutral before manual
takeover. Without radio delivery use `train estop` from another process.
This service depends on ROS and the conductor, and cannot clear the latch.
A clean park requires fresh neutral before manual driving can take over.
Operator-confirmed and disconnected sessions retain their input checks.

### Legacy fixed policy

For an older deployment only, follow the [isolated checks](train-clear.md).
This path pins the two DDS identities at startup. Do not combine it with
the grant directory. The fixed-policy examples below do not apply to
a persistent conductor.

Use a new private directory and separate driver and supervisor processes as
in the ordinary procedure. Both must specify the same entry. For example,
these are the two **standby** roles for an already clear board.

```bash
train supervise reposition --mode "$MODE" --approval "$RUN/approval" \
    --auto-trials 5 --campaign-start clear
train test reposition --mode "$MODE" --approval "$RUN/approval" \
    --auto-trials 5 --campaign-start clear --motor 01 \
    --wagon 'rebuilt reference boxcar'
```

Use `covered` when starting over the board. The calibrated trailing corner
must be at rectified x 245–460 for ordinary covered entry or 100–210 for
clear entry. With a registered view the intermediate range 211–244 can
also establish a covered start. Both participants must see at least
3 mm of horizontal overlap with the first column's center at track depth
for a full two seconds. The board must independently remain obscured.
The sightline runs from the measured optical center in the wall frame
to the outer column at X = −100 mm and intersects the 185 mm track plane.
This estimates lateral overlap only. It cannot establish occlusion by itself.
The Station detector also checks alternating brightness in the centers
of all 63 squares. Inner corners alone can appear even with an outer
square behind the car. Compare the raw and rectified images before
using this condition after a geometry change.
Inspect the actual view against the 48-corner reference and follow the same
side panel throughout a full lighting cycle. The stripe test can follow a
small downward shift if the upper corner continues and several dark rows
separate two bright regions. Recalibrate a changed viewpoint. The empty
board, a disconnected battery or a weak edge cannot establish vehicle pose.

The startup policy uses `autonomy.campaign_start` equal to that entry,
`batch_limit=5`, `enabled=true`, the two standby GIDs, `max_voltage=3.0`,
`acceleration=1.0`, `deceleration=2.0`, `immediate_zero=true` and
`settle_seconds=2.0` in the same namespace. Standby is bounded to 900 s
per campaign participant and from conductor startup for an unused policy.
Each timer uses its own monotonic clock. Ordinary standby remains 300 s.
No traction ownership is taken during standby. The positioning deadline
ends at motion. Active authority ends on the agreed result, a withdrawal,
a technical fault or an operator stop. Use event-driven recording with
`--retain-all --until-stop` and reserve space for the full experiment and
post-roll before admission. Test the camera transport
at Station, including previous-frame age on DDS receipt, rather than
relying on a nominal frame rate. Preflight should use a full lighting
cycle before connection and fresh evidence again before issuing approval.

Use the ordinary atomic approval mechanism only after physical readiness,
preflight and the campaign connection signal. The seven space-separated
fields are `reposition MODE DRIVER_GID SUPERVISOR_GID 5 CAMERA_GID ENTRY`.
The roles check the identity and policy on the live status publisher.
No per-trial approval or A press is used. Keep B within reach on the Bluetooth PS5
at the desk and keep power isolation available. The approval cannot override the 250 ms watchdogs,
manual cancellation or the latch.

## Decision rules

* At a clear entry, return right and verify placement first. This recovery
  is trial zero. It contributes no round trip. Start each counted cycle by
  clearing left at a +2.20 V target. Stop immediately on visibility.
* At both ends wait for zero duty, electrical settling within ±0.10 V and
  at least 24 distinct camera observations over two seconds with at most
  three pixels of spread. Both roles vote on the session, attempt, launch
  level, trial and stop phase. An expected board transition alone cannot
  complete a motion. At least 5 mm of displacement is required. Check
  stable Station placement after the return. The next return must be
  within 15 mm of the previous one.
* The first uphill launch target is −2.95 V. At 5 mm of progress request
  −2.45 V for the remainder, then zero at first occlusion. After two
  completed cycles without a retry, try −2.70 V. The search ladder is
  −2.70, −2.95, −3.00 V. These are target caps. Ramping may prevent
  reaching them. Acceleration stays at 1 V/s throughout.
* Only a failed uphill start with less than 3 mm progress after 3.75 s
  and measured feedback at or below −2.20 V can suggest low starting
  torque. Require four fresh equal-header pairs in the moderate band
  (180–400 mA Station and 70–180 mA far) without prior excessive load
  or pairing uncertainty. Request zero, prove the same clear pose and
  rest again, and require both fresh votes before the next step. Allow
  at most two such retries in total and never exceed the ceiling.
* Four scans with less than 3 mm progress above 450 mA at Station or
  300 mA far end the session. Gaps over 160 ms reset a run of scans.
  With little recent motion, four pairs at or below 140 and 60 mA at
  |measured voltage| ≥ 1.5 V raise a possible contact failure. Neither
  result warrants increasing voltage. These are provisional envelopes,
  not calibrated motor diagnoses. Never sum the RMS readings to estimate
  combined current.
* A lost edge or stream, excessive rollback, unexpected polarity, invalid
  position, overcurrent, fault, input interruption or takeover ends the
  experiment. Each leg and each stop has a five-second budget. The
  displacement guards are 205 mm left and 120 mm right. Account for
  coasting beyond the observed edge. Unexpected physical failures require
  a stop and preserved evidence. Only annotate a derailment or a
  **3 foot failure** with independent physical evidence.

## Closeout and regression

Retain the native recording, manifest, motion trace, original frames,
both role logs and incident records. Review `start_failed`,
`retry_rest_verified`, `cruise`, `recovered`, `trial_complete` and
the final stop reason. Count only mutually verified complete cycles.
An unapproved timeout can end with unobserved output flags. Check fresh
Station output independently.

After revocation, a consumed campaign discards the two identities. An
unused campaign also loses runtime privileges at its setup deadline.
For the legacy policy only, withdraw approval, remove the temporary override,
reload the service manager and verify the actual running status, including
`enabled=false`, no writers, lease or permit, and zero output. The service
manager reload only changes the next launch. If the running conductor still
has a policy, any necessary restart requires physical isolation first.

Run unit and dispatch tests and the private, localhost-only
`OASIS_SIM_CAMPAIGN=1` variant of `oasis_control/integration/isolated_clear.py`
on a separate DDS domain with no static peers or discovery server. It
exercises recovery, a failed start, a higher bounded launch and five
synthetic cycles. Keep simulated and recorded controller messages off
the live graph. Treat powered results separately from simulation.
