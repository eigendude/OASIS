# Checkerboard observations

Station uses the 8 × 6 inner grid of a bordered print. In SB mode,
`correct_shading` estimates background light one nominal SD square
(32 px) at a time and searches a half-scale image. Both axes scale back
by two because pyrDown samples even coordinates. `check_cells` checks
reprojection in local cell units, alternating interiors and the outside
edges of dark corner cells on the original exposure. Use it only for
a fully framed print with a light margin. The checks default off.

Use the stamped detection for measurements. Invalid frames, malformed
detections and failed grid checks have no usable visibility. A valid miss
means no grid was found. It does not identify an occluder. With cell
checking enabled, legacy park sees a negative Boolean only after two
distinct, consecutive valid misses in source order. Invalid observations
break that sequence and never publish a negative Boolean.

## Offline comparison

A visual review of native SD JPEGs sampled from Motor 01 clips L18,
22, 26, 29, 47, 48, 67, 98, 117 and 120 retained 117 covered and 69
clear images, excluding six duplicate selections and eight borderline
views. These are camera JPEGs, not the raw pixels used by the original
detector. Labels are from inspection, without independent annotations.

| Search | Covered called clear | Clear missed | Visibility flips | Median / p95 ms |
|---|---:|---:|---:|---:|
| Original SB | 17 | 1 | 13 | 57.1 / 85.3 |
| Shading only | 16 | 0 | 9 | 55.0 / 80.2 |
| Shading and validation | 3 | 0 | 1 | 55.7 / 79.5 |

Flips compare adjacent sampled frames of the same visual class within a
clip before Boolean filtering. Latency covers detection on one Mac CPU
thread during local builds. No visible-board detection differed by over
3 px from its clip's median corner set where repeated observations were
available. This tests consistency only. The three remaining false clears
are slight overlaps at the same lower corner in L18. Interior checks
alone left six false clears. The outside edges removed three. Projective
residuals alone caught two of those three and reject synthetic warps.
Extra local line and pitch tests (`strict_grid`) reject synthetic skew
but together missed a dim clear board and caught no additional covers.
They remain disabled. No physical trial was run.
