################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

#
# World-frame AprilTag landmark map published by the landmark server
#

# Map timestamp
#
# header.frame_id is T0 for the OASIS landmark map
#
std_msgs/Header header

# Current world-frame landmark entries
AprilTagMapEntry[] entries

# Conditional covariance of tag poses before the shared J1 alignment.
# Row-major 6N by 6N in T0 (XYZ and fixed-axis angles, m and rad), in entries order, including cross terms.
float64[] pose_covariance
