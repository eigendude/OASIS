################################################################################
#
#  Copyright (C) 2026 Garrett Brown
#  This file is part of OASIS - https://github.com/eigendude/OASIS
#
#  SPDX-License-Identifier: Apache-2.0
#  See the file LICENSE.txt for more information.
#
################################################################################

# Rectified exposure time and optical frame. Angles measure depression of
# optical +Z below the T0 horizontal, positive downward, in [-pi/2, pi/2].
std_msgs/Header header
float64 downward_rad
float64 variance_rad2

# Visual estimate and marginal variance including shared survey uncertainty
float64 visual_rad
float64 visual_variance_rad2

# Effective gravity observation after mount correction. False means vision
# alone, with zero stamp and NaN inertial fields. Never a second visual fix.
bool gravity_used
std_msgs/Header gravity_header
float64 gravity_rad
float64 gravity_variance_rad2
