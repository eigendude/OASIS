################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# Distance on the closed route from J0 toward J1 [m]
float64 distance_m
# Rail contact midpoint in the survey frame [m]
geometry_msgs/Point center
# Position covariance of the midpoint [m^2], row-major XYZ
float64[9] covariance
# Centerline derivative with respect to distance [m/m]. Use cubic Hermite
# for the plan view and linear interpolation of height in the J1 frame.
geometry_msgs/Vector3 planar_tangent
