################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# One result per processed image, including misses and processing errors
# Exact source image stamp and optical frame, never the publication time
std_msgs/Header header

# Size of the original detector input, in pixels
uint32 image_width
uint32 image_height

# Number of inner corners per row and number of rows
uint32 pattern_width
uint32 pattern_height

# False on conversion or detector failure. A valid miss has found=false.
bool valid
# True only for a complete pattern in this image
bool found

# Interleaved x,y pixel centers in OpenCV order, row by row. Origin at the
# upper left, x right, y down. No rectification or orientation normalization.
# Exactly 2 * pattern_width * pattern_height values on success, empty otherwise
float32[] corners_xy
