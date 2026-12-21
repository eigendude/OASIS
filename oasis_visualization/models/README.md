# Fredrik desk

[The original SolidWorks part](Fredrik%20Desk.SLDPRT) is 248832 bytes.
Its SHA-256 is
`95df133dcc1916cd36cf13ee454d6a80d9e7e76b5c45917d532041f85e7d1c9c`.
The original modification time is 2014-08-26 19:54:49 UTC (1409082889).
Git stores the bytes but discards file modification times. To restore the
timestamp after a fresh checkout, run this in the models directory.

```sh
TZ=UTC touch -t 201408261954.49 'Fredrik Desk.SLDPRT'
```

[The runtime mesh](fredrik_desk.obj) comes from the saved tessellation
of the Default configuration. It includes the rounded edges, underframe,
posts and feet. Only the OBJ is needed in the installed package.

For this part, inflate the zlib data after the 24-byte header in
`Contents/DisplayLists__ZLB`. The 48 face records contain 101 triangle
strips. Each strip-length array has a little-endian uint32 header
`4, 8, 2, count`. The following XYZ and normal arrays have headers
`12, 100, 2, count` and float32 triples. Reverse the first two vertices
of every odd triangle within each strip to preserve outward winding.
Check the cross products against the stored normals. Weld positions at
eight decimal places in metres. Each of the 498 edges belongs to two
oppositely wound triangles (168 vertices, 332 triangles).

The tabletop center is the origin. Map SolidWorks XYZ to J1 axes as
`(-X, Z, Y)` in metres. The desk measures 1.38430 m along the track,
0.720725 m across and 0.7350125 m high. The loader accepts plain
`v x y z` and `f i j k` records with positive one-based indices.

## Shared placement

MegaPegasus publishes [the desk poses](../../docs/camera-localization.md#desk-poses)
on `/oasis/world/desks`. The Hallway color view constrains the corners
and feet. The rectified Falcon view refines the wall-side edges at
Station and the middle desk. The distant edge is less distinct, so the
far desk uses the Hallway fit. All three tops lie 19.2 mm below J1 in
the [rail survey](../../docs/boxcar.md). The two gaps remain open under
the girder bridges.

Both views resolve the nearest mesh surface at each pixel, then look
up reversed Viridis from optical Z in that camera. Hallway keeps a
nonblack Kinect pixel only if the measured depth is positive and more
than 90 mm in front of that surface. With matching rectified color,
Hallway then copies [objects above the desk](../../docs/boxcar.md#tabletop-color)
from the camera, including their original black pixels.
Falcon blends 33% mesh and 67%
rectified camera color once per covered pixel. The board, track, tags,
car and pose strokes are drawn over the result.
