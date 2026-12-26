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
# Mounting surface, centered laterally between the rails in T0 [m].
# Level track laid directly on the tabletop has center.z = 0.
geometry_msgs/Point center
# Registered rail-top midpoint at this chainage, including the survey
# correction at grade breaks. Use this curve for wheel contacts [m].
geometry_msgs/Point running_center
# Position covariance of the mounting center [m^2], row-major XYZ
float64[9] covariance
# Centerline derivative with respect to distance [m/m]. Use cubic Hermite
# for the plan view and linear interpolation of height in T0.
geometry_msgs/Vector3 planar_tangent
# T0 from Jn. +X follows the outgoing grade, +Y left, +Z above the rails.
# Physical heading on straights can differ from the smoothed plan derivative.
geometry_msgs/Quaternion orientation
