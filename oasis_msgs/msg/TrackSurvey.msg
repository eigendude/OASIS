################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See DOCS/LICENSING.md for more information.
#
################################################################################

# Fixed survey on /oasis/track/survey. The stamp is publication time.
std_msgs/Header header
# Physical J1 underside in T0 with shared registration uncertainty.
geometry_msgs/PoseWithCovariance j1
# T0 coordinates. Array index is joint ID. J78 closes the loop at J0.
oasis_msgs/TrackJoint[79] joints
# Mounting center XYZ covariance in T0 [m^2], row-major (237 by 237), J0 through J78.
# Adjacent supports and the repeated seam are correlated.
float64[<=56169] center_covariance
