# Bounded observational world queries

This is an opt-in local execution and retention layer for the
[post-validation API](world-flow.md). There is no public transport, new
qualification prerequisite, launch file or controller binding.

## One association, one serialized caller

Construct the existing Evidence and Fusion from current validated support.
Use the same epoch, clock, signed factor and withdrawal contracts as before.
Ingest arrivals as they arrive, including bursts and delayed original
evidence. Drive ticks from absolute deadlines on a monotonic scheduler.
Pass **actual** use times in the fusion clock to all methods. Skip missed
slots. Never backdate queued work or supply a scheduled tick as a camera
exposure. A clock reversal needs a new owner.

The following calls illustrate the event handlers within a single
`with Stream(tracker, directory, max_entries=..., max_bytes=...,
max_age_ns=..., source_capacity=..., source_bytes=...) as stream`
lifetime. Pass a separate directory for each writer.

```python
# Once, for one independently established binding
observer = StationObserver(tracker, stream, basis, offset_m=offset_m)

# At a native delivery, using only the owner's single validation result
validated = intake.read_view(packet, publisher, received_ns, used_ns)
if validated is None:
    observer.accept(None, None, used_ns)
else:
    receipt, view = validated
    observer.accept(receipt, view, used_ns)  # Uncalibrated, diagnostics only

# In the serialized event loop, also during silence
source_ids = stream.receipts()
reply = stream.poll(now_ns)
if output_due:
    submitted = stream.tick(now_ns)
```

Pass only independently supported Calibration and Weights to enable
weighted rows. Other sources call Fusion.insert with the original
Reading and the current processing time. Dispatch invalidations before
the next insertion, query or release. Check the exact binding and
sequence first. For a withdrawn active endpoint call Fusion.retract.
For a terminal predecessor or registration loss, cut the camera and
discard its predecessor together. For shared geometry, clock resets
and route or world replacement close the old stream and discard its
association. Ignore events belonging to a retired binding. The external
qualification owner controls decisions, dependency scope and replay.
Keep its original evidence separate from both dynamic stores.

The owner alone mutates the window. A tick solves only if original
evidence changed or expired. Prediction advances uncertainty and keeps
the original observation and anchor times. With insufficient support
there is no two-component output. A numerical Conflict withholds that
query. Never retry by changing a variance or treating a gap as zero speed.

## Bounded work and delivery

- The owner computes the current state, body, signed evidence and compact
  input to the writer. One SQLite thread serializes and persists a private
  report and its immutable rows. No calls into the tracker on that thread.
  There is one outstanding query and at most source_capacity pending
  receipt jobs, including completed receipts awaiting collection.
- A busy tick returns False and increments busy. The owner continues
  accepting measurements. Poll completions frequently between ticks.
  Forward only committed, supported replies. A normal later measurement
  can follow an as-of query. It never renews its timestamps. Releases
  reaching max_age_ns, an expired horizon, blind limit, lag loss, cut or
  withdrawal are suppressed and counted as stale. A silent registration
  expires even if no job is awaiting publication.
- With the optional asynchronous Station sink the immediate digest is
  None. Drain receipts() in order for durable references. Source queue
  saturation or a record over source_bytes raises BufferError and cuts
  Station through StationObserver. source_bytes also limits retained
  compressed source payloads. Size the queue for the largest admissible
  burst. The earlier synchronous History sink remains available.
- A storage exception propagates. Suspend output and discard the affected
  binding before rebuilding. Never continue with an uncommitted key.
  close drains jobs on teardown and can wait for filesystem recovery.
  Keep teardown and optional readers off the intake loop. The job count
  bound does not guarantee an I/O completion time. Downstream displays
  must use a bounded latest-value consumer. They have no callbacks into
  the serialized owner.
- Row count and lag bound the numerical window. Bind packet sizes,
  factor widths and active source counts at admission. Retired epoch IDs
  are retained for the life of the association to prevent replay.
  Rotate the association at a real re-registration boundary instead of
  letting unbounded churn accumulate. Never drop tombstones to save space.

## Local storage

History and oasis.world.query/1 remain compatible. Journal in
world/journal.py returns oasis.world.query/2 with the same marginal
fields. Resolve its evidence_sha256 only through Journal.load in that
directory. The key hashes the versioned manifest bytes. The manifest
binds the exact full report through ordered content references. Re-encode
the loaded dictionary with archive.encode to recover the canonical full
JSON. Full report digests and manifest digests have different domains.
There is no automatic conversion or automatic restoration of validity.

The manifest contains every query-dependent field and signed gain.
Numerical state and pose factor arrays use little-endian binary64 with
ordered names and widths. Integer times remain integers in canonical
metadata. Store fixed observations and original source bytes individually
with level-one zlib. A one-window identity cache avoids serializing
unchanged rows. Each query is independently reconstructible without
walking a chain of deltas. Raw dynamic coefficients avoid recompression.
Static world revisions remain in the general archive.

The writer verifies references, summary, digest and retained bytes,
commits new parts, manifest and FIFO eviction together in SQLite WAL
mode with synchronous FULL, then releases the reply. A failed transaction
rolls back. Each referenced block records the newest containing manifest.
FIFO removal can delete it once this manifest is evicted. Repeated reads
or duplicate writes cannot extend retention. Count and unique payload
budgets exclude SQLite pages, indexes, free space and WAL. A pinned WAL
reader can delay checkpoints. The writer bounds checkpoint retries and
rejects further writes past its WAL guard until recovery. Use short
read transactions. Keep both the database and its WAL during recovery.

Missing snapshots raise KeyError. Missing, damaged or inconsistent parts
fail verification. Never substitute the latest result. Independently
retained qualification evidence cannot depend on the presence of any
dynamic snapshot. Durable hashes verify content identity, not validity.

## Numerical review

Window uses accelerated.supported only on the forward-supported component.
Reference smoothing.fit is unchanged. For offline comparisons set
tracker.window.optimized to False **before** first insertion. No runtime
toggle or switching based on a result. Both paths preserve the original
process columns, pixel blocks, clock iteration, joint covariance,
conditional rank and original statistical thresholds.

For the diffuse design X = H D, let N be the transposed orthogonal
complement from the full QR of X. R is the signed input error minus H G.
Set A = N R. The reference uses a wide SVD of A. The accelerated path
reuses QR across clock iterations and diagonalizes the smaller A Aᵀ only
for clearly full-rank contrasts. For base gain B the conditioned gain is

    B − (B R + G) Aᵀ (A Aᵀ)⁻¹ N

Apply the eigenbasis with square-root scaling. The implementation never
estimates a reduced numerical rank from a squared spectrum. Weak
separation, poorly conditioned designs, singular or deterministic
constraints, nonconvergence and borderline decisions go through the
reference. Accumulate each shared clock correction at its actual row and
column, including repeated indices. The final signed factors remain
gain R + G. No independence approximation, covariance floor or shortened
history is needed.

For a single current query propagate the terminal two rows and the new
process block. Full historical prediction remains available for joint
queries. Differentiate both axle locations once with respect to
chainage. Add the signed propagated derivative to the direct geometry
and wheelbase effects on each original shared column before forming
outer products. The relay recomputes the same decomposition. Residual
chi-square per rank is a batch diagnostic. A local jump can be diluted
by more contrasts, so never infer continuity or physical qualification
from that statistic.
