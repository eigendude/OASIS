################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

"""Dimensions and calibrated sampling rows of the reference boxcar."""

# Station's 9 by 7 square calibration print, at full size
CORNERS: tuple[int, int] = (8, 6)
PITCH_MM: float = 25.0
SIZE: tuple[int, int] = (640, 480)
# Right edge of the camera-facing yellow panel, above the black stripe
EDGE_ROW: int = 318
# Perpendicular distance from the print plane to the J1 rail contact
# midpoint, in mm. The December 18 Station tie fit gives 156.496 mm.
TRACK_MM: float = 156.5
# Four studs of body width put the visible side two studs nearer the lens
DEFAULT_FACE_MM: float = TRACK_MM + 2 * 8.0


# Paired landmarks place the guard 34–39 px right of the stripe at SD.
TIP_OFFSET: int = 37
