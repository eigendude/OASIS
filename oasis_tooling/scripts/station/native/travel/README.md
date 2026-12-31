# Station native travel candidate

Build this directory separately with CMake and run CTest. The library
has no camera access, ring reader, ROS publisher, control input, runtime
install or modification to the commissioned detector. The tests use
synthetic images. The pinned contact registration is still mandatory.

The intended caller is the existing Station reader after its authoritative
submissions. Use the already computed native panel observation and the
same exposure's packed I420 image. Only the separate, reviewed lock
monitor may supply a positive lock revision for that exposure. No current
lock means no travel evidence. The caller must handle invalidation at the
source. The single-producer Channel copies only the 96 × 96 Y crop.
Call offer once per exposure after submission. Poll from a separate worker.
A full slot drops the incoming sample and cuts the next pair. Empty polls
clear the output. Consumers must independently check age and lock validity
at use, including after a stall. Never let a slow
consumer retain the DMA mapping, camera request or ring slot. Do not
start another reader or run the detector a second time.

A pair needs adjacent ordinals and sequences, advancing clocks, the same
generation, lock, crop and registration, and two supported panel fixes.
Forward and reverse Lucas–Kanade checks reject weak texture and inconsistent
motion. The fixed plane approximation projects horizontal motion at the
observed side depth. Cross-check against absolute panel movement. Keep the
exposure pair, feature coordinates, raw observations, calibration digest,
sensor time interval and signed displacement together. Velocity shares
the displacement exactly. The 2 × 2 scale matrix propagates a conditional
pixel perturbation through both values. Its one-pixel floor is a sensitivity
test. Absolute covariance, common calibration, lock error, timing bias and
the placement estimate remain unresolved.

Before any commissioning change coordinate the lock support, queue,
record layout and digest with 2L.16. Verify timing and rejection on the
Pi and maintain independent protection. Never treat a missing estimate
as zero travel or as permission to move. MegaPegasus should consume only
the accepted evidence for travel, with no duplicate luminance or flow.
