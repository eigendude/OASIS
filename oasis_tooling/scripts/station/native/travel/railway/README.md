# Experimental railway measurement

Build this directory separately with CMake and run CTest in the build
directory. The normal Station reader does not start this worker. The
optional attachment borrows staged native pixels only after the source
reader has completed its own submissions. Keep all control, calibration
adoption, qualification decisions and estimator updates outside the worker.

## Inputs and lifetime

The caller supplies a pinned projection, a registration witness, the
immutable reference and the exposure header. Allocate one Reader per
binding. Borrow its measurements only until the next call. Close it
before disposing of the native library. The registration provider and
the image layout must agree on pixel format, aperture locations and
camera epoch. A gap invalidates the previous correspondences. A withdrawn
registration cannot be restored by better residuals on a later frame.

The profile reader uses both rail heads for independent checking. A
physical fit cannot train on them. The mask selects sleeper support
before residuals are evaluated. Compare raw normalized correlation and
high-pass LK in both directions. Temporal LK requires contiguous source
clocks, sequences, counters and support. Wall displacement is in pixels
and cannot establish a new camera pose.

The optional section probe needs a separate 128 by 12 luma strip at
U512 V448 in addition to the existing staged bands. Pass a null strip
to mark dependent patches unavailable. Do not read unstaged pixels.

## Numerical conventions

The fixed-size solver consumes 24 sleeper scalar coordinates followed
by 59 vertical observations on each head. Its design matrix contains
signed image derivatives. Visibility and fit or validation roles remain
separate. Keep all failures. The triangular condition estimate and
residuals describe the trial fit only. A gap between visible centres
can hide independent motion even inside the observed span.

The optional projection adapter uses millimetres internally for the
straight section. Positive X follows material chainage toward J1, Y
points away from the wall and Z points up. Lift knots are 128 mm apart.
Positive bank raises the positive Y head. The 208 mm horizontal scale
and 20 mm half-gauge put rotation effects in displacement units. Convert
modal coefficients using UNITS before interchange. Evaluate the original
and current endpoints independently. Preserve physical rear on the
fixed axis separately from material contact and material-frame rear.

The diagnostic sidecar is offline only. It has no native/1 topic, live
publisher, expiry extension or qualification authority. Its single-pass
audit requires immutable record digests. Every linked displacement must
have two supported endpoints still fresh at use. A transport failure
invalidates continuity. Signed derivatives describe shared observations
and must not be treated as independent covariance estimates.

## Verification

The standalone tests use synthetic inputs. Run pytest on this directory
and the sibling runtime directory with both on the Python import path.
Enable STATION_RAILWAY_PACE for the separate paced replay entry point.
The freestanding Cortex-A72 build includes the bounded solver, head
reader and mailbox. It does not include the OpenCV matcher. No build
here establishes Pi throughput or physical qualification.
