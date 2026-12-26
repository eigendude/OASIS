################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# Source optical frame and ROS exposure timestamp. The camera maps this
# exposure to T0. Fixed axes in XYZ, radians. Intrinsics are row-major.
std_msgs/Header header
string camera
geometry_msgs/PoseWithCovariance camera_in_t0
float64[9] k
# Empty on a rectified grid, four for equidistant, five for plumb_bob.
float64[] distortion

# Matched footprint centre, apparent height and local contrast score.
# Score is a ranking statistic, not a probability.
float64 u_px
float64 v_px
float64 height_px
float64 score
# Conditional image localization model, row-major (u,v), px^2.
float64[4] pixel_covariance

# Sensitivity of this estimate's XYZ (m) to this observation's camera
# pose (3x6) and footprint centre (3x2). Both matrices are row-major.
# Reuse of a camera or landmark does not create independent draws.
float64[18] pose_jacobian
float64[6] pixel_jacobian
