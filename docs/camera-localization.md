# Camera localization at J1

MegaPegasus owns the live landmark map in `/oasis/landmark_map`, inside
`/oasis/perception_container_oceanplatform`. Its baseline is
[`train.yml.gz`](../oasis_visualization/config/train.yml.gz), loaded through
the installed `oasis_visualization` package. The track survey supplies J1 and
its covariance. The train HUD retains the tag-0 frame named `world`. The
camera topics below use `J1`, with the origin at rail joint 1, X towards J2,
Y towards Station and Z up. The rear wheel contact can be displaced from J1
even when the car is parked.

## Map topics

| ROS topic | Message | Contents |
| --- | --- | --- |
| `/oasis/world/apriltags` | `oasis_msgs/AprilTagMap` | tag36h11 IDs 0–9, print centres and orientations |
| `/oasis/world/checkerboard` | `geometry_msgs/PoseWithCovarianceStamped` | Station print centre, X right and Y up |
| `/oasis/world/desks` | `geometry_msgs/PoseArray` | Three Fredrik tabletop poses in J1, from Station to the far turn |
| `/oasis/world/j1` | `geometry_msgs/PoseWithCovarianceStamped` | Identity pose with the survey alignment error expressed on J1 axes |

Use reliable, transient-local QoS with depth one. Match the revision stamps
before combining topics. The timestamp is publication time. Covariances
are 6 by 6 in XYZ and fixed-axis rotation order, in metres and radians.
Tag poses include the lever arm of the uncertain J1 origin. The tracker
removes this common contribution before propagating pixel and print errors
through the pose fit, then adds it once at the camera centre. It treats the
remaining print errors as independent. Map entries have no current pixel
observation, so their reprojection error is NaN.

### Desk poses

The [Fredrik mesh](../oasis_visualization/models/README.md) has its
origin at the tabletop center. The `desks` double-array parameter on
`/oasis/landmark_map` updates all three poses in one operation. Supply
three groups of six values, each containing XYZ in metres followed by a
Rodrigues rotation vector in radians. The survey defaults are in
[`DESK_SURVEY`](../oasis_visualization/src/ros/landmarks.hpp).
The desk array carries no covariance and does not enter the camera solve.
Both renderers consume the retained array. They leave out the desks until
they have a valid map and a camera pose for the exposure.

### Updating a moved landmark

After measuring a new pose, set the corresponding double-array parameter
`tag_0` through `tag_9` or `checkerboard` on `/oasis/landmark_map`. The 12
numbers are J1 XYZ in metres, the Rodrigues rotation vector in radians,
then six positive one-sigma errors in that order excluding J1 uncertainty.
Use a typed empty double array to restore the survey. Changing a parameter
publishes a new revision and clears camera velocity histories. A bad
observation alone never moves a print in the map.

Runtime changes last until restart. To retain a measurement, include its
parameter in the standard ROS parameter file for `/oasis/landmark_map`
under `ros__parameters` in `~/.config/oasis/landmark_map.yaml` on
MegaPegasus. Omit any unchanged landmarks. That file is optional.

## Camera topics

The prefix is `/oasis/hallway` on Cinder, `/oasis/falcon` on Precision or
`/oasis/station` on MegaPegasus. Each process hosts a `world_camera`
component. The exposure clock drives all fits.

| Suffix | Message | Meaning |
| --- | --- | --- |
| `pose` | `geometry_msgs/PoseWithCovarianceStamped` | J1 from the optical frame |
| `twist` | `geometry_msgs/TwistWithCovarianceStamped` | Linear m/s and angular rad/s on J1 axes |
| `optical_twist` | `geometry_msgs/TwistWithCovarianceStamped` | Same motion on optical axes, X right, Y down, Z forward |
| `forward_speed` | `std_msgs/Float64` | Signed optical Z speed in m/s. Use `optical_twist.twist.twist.linear.z` for stamps and variance. |

Hallway uses the rectified HD mono detections with the measured per-corner
alignment of the rail survey. Falcon uses the full rectified HD detections.
Both require at least two complete, consistent prints. Station uses the local
distorted 640 × 480 BGR stream and the 25 mm wall grid. The board placement
uses Station's direct rail calibration with a covariance allowance for its
difference from the room survey. The fixed-mount search checks the colour
phase and requires at least 12 corners spanning five columns and three rows.
A moved mount outside the local search needs recalibration. The existing
full-board visibility signal and train control rules are unchanged.

A missing pose produces no sample. Twist needs three accepted exposures over
at least 100 ms and fits up to 400 ms of history. A gap above 250 ms resets
the fit. The velocity variance approximates independent per-exposure errors.
The older `optical_pose` topics remain available to the train HUD and observer
in their original survey convention.

## Hallway GPU selection

Cinder enables the optional OpenCL front end for 4-pixel-aligned images.
It uses an Intel GPU for adaptive thresholding, connected components and
gradient boundaries. CPU grouping, quad fitting, refinement and decoding
follow. The Hallway minimum local contrast is 24 grey levels to limit dark
sensor noise. This can suppress faint prints. A failed GPU setup or dispatch
falls back to the reference CPU detector. Verify the AprilTag activation
line in the perception journal, then compare IDs, Hamming counts and corners
on identical exposures before retuning.
