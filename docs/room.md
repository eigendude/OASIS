# Room geometry and physical prints

Start with [room.json](../oasis_perception_py/config/room.json). The file
is JSON. It contains the membership of each surface, so adding a print
does not require an ID list elsewhere. T0 is fixed. The lightweight
[Room API](../oasis_perception_py/oasis_perception/spatial.py) uses metres,
radians and parent-from-child matrices. It has no ROS dependency.

## Add a physical tag

1. Choose an unused **family and ID** that the installed detector can
   decode. For example, print tag36h11 ID 42 at actual size. Keep the
   quiet zone clear. Measure the outside of the black square, excluding
   the white margin. Check both dimensions for scaling or distortion.
2. Copy the installed room file to a new revision. Add a record under
   `landmarks`. For a vertical print on W0 with its centre at T0
   X = 1.35 m, Z = 0.42 m and ink 2 mm in front of the wall, use

   ```json
   {"family":"tag36h11","id":42,"surface":"W0",
    "u_m":-1.35,"v_m":0.42,"rotation_deg":0,"standoff_m":0.002,
    "size_m":0.150,"reference":false}
   ```

3. Generate a **new** overlay against the unmodified native survey in
   a sourced OASIS environment. Example from a source checkout, using
   an edited file and a fresh output path in the configuration directory

   ```sh
   site="$HOME/.config/oasis"
   python3 -m oasis_perception.train.landmarks "$site/room.json" \
     oasis_visualization/config/train.yml.gz "$site/room-r2.yml.gz"
   export OASIS_LANDMARKS="$site/room-r2.yml.gz"
   ```

4. Use the same overlay and survey on all map, launch, observer, tracker
   and renderer processes at their next coordinated start. Omit the
   variable to use the shipped room. Preserve both files and hashes with
   recordings. This is startup configuration. Changing it needs no new
   interface or build. Check detections, the keyed map, the SceneAt reply
   and the HUD on an independent exposure. Verify the projected corners
   using cameras localized without the new print. Enable `reference` only
   for a supported stationary placement and regenerate the overlay.

Move a print by editing its U, V, orientation and standoff. To replace a
surveyed placement, remove `survey`, provide a complete mount and size,
and remove obsolete evidence flags. This drops all old camera-specific
residuals for that print. Remove a print by deleting its record. An ID
has no meaning as an array index. The ROS ID is a nonnegative int32.
Use the detector's canonical family name, including the tag prefix.
For example, tag25h9 supports ID 10 but its codebook has no ID 42.
One detector runs per family. The join requires identical exposure
headers, including frame, and drops incomplete batches after eight
pending stamps. Camera-local TF uses the configured black edge for
known detections. Only the standard Falcon stream publishes these
detection transforms. They confer no world reference. The HUD draws
other families as labeled outlines, without synthesizing 36h11 bits.

## Frames and attachment

The translation `xyz_m` and rotation vector `rvec_rad` express a child
in its named parent. Omitted components are zero. Every surface's XY
plane is its face. +Z is the outward normal. U and V follow local X
and Y. Positive rotation is right handed around local Z, in degrees in
the mount record. A standoff is signed along the normal. For W0,
U points along **−T0 X**, V along +T0 Z and the normal along +T0 Y.
This keeps the surface basis right handed, with U rightward as seen
by a viewer facing the wall. W0 is built in and cannot be redefined.

W1 is the far wall. Its origin is the tabletop corner (4.420, 0, 0) m
in T0, 580 mm past the original J30 along +X. In W0 coordinates this
is U = −4.420 m followed by a +90° turn about V. W1 has U along −T0 Y,
V along +T0 Z and its room-facing normal along −T0 X.

Tag 2 lies flush on W1. Keep the surveyed centre within the wall and
the best fitting in-plane rotation. The original optical centre was
9.56 mm beyond the wall and its normal differed by 8.26°. These are
survey residuals. The optical and Hallway corner sets remain separate
from the physical mount.

A print pose is the product of all parent transforms, the surface
transform, translation by (U,V,standoff), and the in-plane rotation.
An unattached print takes `xyz_m` and `rvec_rad` in T0 or another named
parent. Do not mix these forms. Checkerboards use the same placement
rules and specify `width_m` and `height_m`. The Station reader requires
its calibrated 9 by 7 square pattern at 25 mm pitch. A different pattern
requires compatible detector and camera calibration.

Example additions to the existing objects, surfaces and landmarks

```json
{
  "objects": {
    "cupboard": {"parent":"T0","category":"repositionable",
                 "xyz_m":[2.1,1.0,0],"rvec_rad":[0,0,0.043]},
    "door": {"parent":"cupboard","category":"movable",
             "hinge":{"axis":[0,0,1],"pivot_m":[0.05,0,0],
                      "angle_rad":0.2,"sigma_rad":0.01}}
  },
  "surfaces": {
    "cupboard_front":{"parent":"cupboard","rvec_rad":[1.57,0.01,0]},
    "door_panel":{"parent":"door","rvec_rad":[1.57,0,0]}
  },
  "landmarks": [
    {"family":"tag36h11","id":10,"surface":"door_panel",
     "u_m":0.25,"v_m":0.4,"rotation_deg":0,"size_m":0.15}
  ]
}
```

The default category is fixed. Repositionable furniture needs an
explicit location. Mark an unmeasured placement `unknown: true`.
A movable object or hinge needs a measured epoch `stamp_ns`. An
unstamped door like the one above has no current world pose. A hinge
acts on the zero-angle transform about its parent's pivot and axis.
Call `Room.frame` or `Room.place` with a dictionary of measured
parent-from-object Placements to update a subtree. Mixed nonzero epochs
are rejected. Static exports never latch moving poses. Unknown entries
stay uninitialized, and moving descendants cannot become references.
The live TV driver supplies the panel transform for tv_face. The dated
four-corner curl model applies only to the original taped sheet.
Remove `original_corners` for a replacement or moved sheet.

For other moving objects the time-dependent API accepts an independent
camera fix, the measured optical-from-print transform at that exposure
and the known object-from-print mount. `observed_object` returns
T0-from-camera × camera-from-print × inverse(object-from-print).
Pass all bodies supporting the camera as `used`. The API rejects a
circular fix. This is a pose calculation for callers with observations.
For several prints on one body, pass their same-epoch estimates to
`refine_object` to fit a common pose with full shared covariance. Keep
the returned per-observation residuals. It requires independent noise
in addition to common factors and small initial orientation differences.
Only the TV has a resident motion source in this layout.

Use six standard deviations in `sigma`, ordered XYZ then fixed-axis
rotations in metres and radians. These are local independent inputs.
Parent and hinge sources are common to descendants. Placement retains
source factors through inversion and composition, including lever arms.
`a.cross(b)` gives the full shared block. The scene carries 6 by 6
marginals and joint 6N by 6N pose covariance in record order.
New unquantified mounts use 10 mm and 25 mrad floors. These are model
assumptions. Retain survey covariance and raw residuals separately.
Check individual measurements before reducing a floor.

## Survey audit

The December 18 coordinate table and detector quads in
`falcon-tag-survey/20261218-201145` identify the prints. The corresponding
Falcon and Hallway views in `track-survey-20261218` distinguish the paper,
wall, display and nearby furniture. All original IDs are tag36h11.

| ID | Support and treatment |
| --- | --- |
| 0 | Confirmed W0. Retain the visible in-plane tilt. |
| 1 | Near lamp. Exact backing unresolved. Keep the measured free pose. |
| 2 | Confirmed W1 below the TV. All four physical corners lie at X = 4.420 m. |
| 3 | Beside the desktop tower. Tower attachment remains provisional. |
| 4 | Near cupboard. Face and possible door unresolved. Keep free. |
| 5 | Confirmed W0 below display. Only one oblique Hallway constraint in the fit. |
| 6 | Far cupboard area, dim. Keep free pending a better view. |
| 7 | Confirmed hanging TV sheet, excluded from static registration. |
| 8 | Confirmed W0 along the straight. |
| 9 | Confirmed W0 along the straight. |
| Station | Confirmed W0 checkerboard, normal along +Y. |

Provisional labels describe nearby objects. They impose no plane or
hinge. Their historical stationary optical registrations remain active.
If an object moves, disable its reference until remeasured. The
`Room.candidates` method filters by distance and normal for inspection.
Only an explicit confirmed assignment can constrain a surveyed print.
See [the calibration comparison](coordinate-migration.md#checkerboard).

### Architectural calibration

Use `calibration.mount.Mount.surveyed` on an explicitly assigned survey
entry. It resolves the static support through the same room graph as the
landmark exporter. Its residual is the signed centre distance in metres
(positive into the room) and the difference between unit normals in T0.
Rotation about the print normal and both in-plane translations stay free.
Apply this factor once per sheet. Share one surface displacement across
all its observations. Carry the full parent covariance from Placement.
A flat mount alone does not calibrate a lens.

The W1 measurement in room.json records provenance. The original J30
reference stays fixed. The surface transform is authoritative even after
moving track. A null measurement sigma means unknown precision. Sweep
a proposed increase in wall X as a negative inward offset, in metres.
Keep that sensitivity separate from local survey covariance.

In a resolved layout, optical minus physical and hallway minus physical
are corner corrections in metres. Apply each once on its own grid.
Station uses station_from_board. Never feed a reprojected quad back as
an independent observation. Regenerate the native scene and any selected
landmark override together. Verify both print metadata and all three
corner arrays before reusing a previous optical background.
