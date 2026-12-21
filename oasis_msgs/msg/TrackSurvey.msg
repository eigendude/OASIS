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
# J1 axes and origin in WORLD, including shared alignment uncertainty
geometry_msgs/PoseWithCovariance j1
# WORLD coordinates. Array index is joint ID. J78 closes the loop at J0.
oasis_msgs/TrackJoint[79] joints
