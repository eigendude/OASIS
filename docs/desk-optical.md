# Native Desk optical measurements

The [Desk camera](macbook-camera.md) feeds the train panel detector
before BGR conversion and HEVC encoding. The MacBook Desk launch resolves
the installed `oasis_visualization/config/train.yml.gz` through the ament
index and passes its absolute path as the read-only `desk_survey` string.
The component default is empty. No other AVFoundation host is opted in.
A missing package or unusable survey leaves video available. The built-in
camera uses its unmirrored 1920 × 1080 view with matching CameraInfo.

Verify the effective parameter, the mapped component and camera executable,
and a single writer at the optical topic. The startup log calls the
branch “shadow” even when a production receiver subscribes. Check the
receiver’s accepted source, exposure, writer lifetime and revision before
claiming estimator use. Preserve the camera, HEVC settings and Precision
relay when withdrawing the optical branch. Omit the survey or pass an
empty string at the next approved component load. Respect operator stops.

## Pipeline and limits

AVFoundation maps the sample PTS to the host clock, then adds the measured
wall offset. This same integer Unix nanosecond stamp identifies video,
calibration, registration and every candidate revision. The camera callback
does no optical processing. At publication the component hands off a retained
sample and the same CameraInfo that video uses. This runs even with no
video readers. An occupied handoff slot gives way to the newest frame.
Contention drops the offer. There is at most one more camera buffer being
packed. Read both planes under the CoreVideo read lock with their own
strides. Keep one packed copy per pending exposure so an independent pose
can correct the observation without keeping the camera pool locked.
The maximum is eight pending pictures (24,883,200 bytes) and the causal
expiry is 250 ms from the original image stamp. A full queue retires the
oldest exposure. Unsupported formats and missing registrations have
explicit outcomes. The worker keeps up to 32 queued registration rows
and eight early joins. Sequence discontinuities break continuity.

The validated input is 420v, studio-range BT.709, TopLeft chroma and
native orientation. Use calibrated distorted pixel centers with the origin
at the upper left. The original survey and lens are never rectified.
The same C++ Vision::Measure implementation on MacBook and MegaPegasus
searches the surveyed axle chord independently at 12 mm pitch, then
refines up to two disjoint modes at 2 mm pitch. The nominal support
stencil records six facing-side columns across the two yellow flanks
and stripe at 68, 83 and 108 mm. Its integer [x, y, Y, Cb, Cr] tuples
audit the winning chainage. They are separate from the full projected
two-face scoring grid and its vertical residual search.

Precision publishes `/oasis/desk/registration` with the exposure-specific
T0 pose, alignment covariance, map revision and generation. Only current
independent observed, moving or filtered results can produce an exact
measurement. Never promote a prediction, a confirmation of a held pose,
or an image without panel evidence. Three stationary registrations can
enable a provisional pass. CameraEpoch excludes the swept volume from
its quarter-scale static image test. Its 135 ms lease runs from the last
independent exposure and cannot be renewed by flow. Require the same
lens and stationary evidence. The existing guard rejects p75 movement
over 0.5 native pixel or p90 over one pixel. A slow movement below these
limits remains possible. Reset, motion, invalid registration, clock or
calibration changes and expiry invalidate outstanding provisional evidence.

## Receiver contract

The producer topic `/macbook/optical/desk` uses std_msgs/String, volatile
best effort with depth eight. Schema `oasis.desk.optical/1` carries
source `native`, camera `desk` and source_id 16. Retain original UTF-8,
DDS writer GID, publication sequence, local receipt and incorporation
separately. Index a producer by publisher lifetime, generation, sequence
and sensor_ns. Join alternatives by source bit and exposure_ns. Revision 1
has a null parent. Each successor cites SHA-256 of the previous original
payload without line terminator. Reject missing parents, replay or
conflicting identities. A provisional hit is retractable. Observed
candidates or an exact missing result supersede it. A retract removes
only provisional evidence. Rejected or unsupported input supplies no
observation. Keep an independent exact ledger for irreversible decisions.
Never combine native and decoded evidence at the same key. The central
receiver owns selection, replay and fallback. Keep decoded tracking active
until qualification, including when no supported native revision exists.

The detector reports rear axle chainage s_m in increasing J0 to J1
metres, appearance score, resolved fraction, local search scale_m and
shared_m (projection plus hidden length allowance). Neither this scale
nor its square establishes calibrated absolute accuracy. variance_m2 is
null pending independent calibration. Preserve the row-major pose
covariance in T0 (xyz metres, fixed-axis radians), survey XYZ block in
m², pixel tangent in px/m and common calibration identity. The numeric
projection uses the production tangent Jacobian and marginal camera
covariance including alignment. Do not add this covariance twice or
average repeated lens, survey, pose or hidden-length effects away.
The calibration digest covers frame, dimensions, distortion model,
K, D, R, P, binning and ROI in classic-locale space-separated form
with 17 significant digits. geometry_sha256 hashes the compressed file.
track_sha256 is the embedded survey identity. Compare both at admission.

Unix clocks end in _ns except explicit steady _mono_ns markers, host
ticks and CPU durations. Arrival, before and after are host ns. The clock
pair brackets the Unix read. Preserve the CMTime value, scale and host
PTS. Frame duration is cadence. Only a reported EXIF interval populates
aperture_ns. The physical shutter epoch, readout and absolute clock error
remain unresolved. publication_ns precedes handoff to ROS. Worker CPU is
thread CPU through the detection step. Preview timing includes flow and
any early sweep. Count that work once per exposure. Application drops,
video and optical replacement, and registration loss are cumulative.
Use independent DDS sequences for delivery gaps. The worker never writes
a research archive or opens another camera.
