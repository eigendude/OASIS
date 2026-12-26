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
# J1 is one brick (+0.0096 m) above J1_base, with shared alignment error.
geometry_msgs/PoseWithCovariance j1
# J1_base coordinates. Array index is joint ID. J78 closes the loop at J0.
oasis_msgs/TrackJoint[79] joints
